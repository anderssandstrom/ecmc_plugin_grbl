/*************************************************************************\
* Copyright (c) 2019 European Spallation Source ERIC
* ecmc is distributed subject to a Software License Agreement found
* in file LICENSE that is included with this distribution. 
*
*  ecmcGrbl.cpp
*
*  Created on: Mar 22, 2020
*      Author: anderssandstrom
*      Credits to  https://github.com/sgreg/dynamic-loading 
*
\*************************************************************************/

// Needed to get headers in ecmc right...
#define ECMC_IS_PLUGIN

#include <sstream>
#include "ecmcGrbl.h"
#include "ecmcGrblRtBudget.h"
#include "ecmcPluginClient.h"
#include "ecmcAsynPortDriver.h"
#include "ecmcAsynPortDriverUtils.h"
#include "epicsThread.h"
#include "ecmcMotion.h"
#include <iostream>
#include <fstream>

extern "C" {
#include "grbl.h"
}

// Shutdown is polled by the non-RT C parser, including nested waits.
static std::atomic<bool> grblStopping{false};
extern "C" int ecmc_grbl_stopping(void) { return grblStopping.load(); }

// Global grbl vars
int enableDebugPrintouts = 0;
int stepperInterruptEnable = 0;

system_t sys;
int32_t sys_position[N_AXIS];         // Real-time machine (aka home) position vector in steps.
int32_t sys_probe_position[N_AXIS];   // Last probe position in machine coordinates and steps.
volatile uint8_t sys_probe_state;     // Probing state value.  Used to coordinate the probing cycle with stepper ISR.
volatile uint8_t sys_rt_exec_state;   // Global realtime executor bitflag variable for state management. See EXEC bitmasks.
volatile uint8_t sys_rt_exec_alarm;   // Global realtime executor bitflag variable for setting various alarms.
volatile uint8_t sys_rt_exec_motion_override; // Global realtime executor bitflag variable for motion-based overrides.
volatile uint8_t sys_rt_exec_accessory_override; // Global realtime executor bitflag variable for spindle/coolant overrides.

#ifdef DEBUG
  volatile uint8_t sys_rt_exec_debug;
#endif

// Thread that writes commands to grbl
void f_worker_write(void *obj) {
  if(!obj) {
    printf("%s/%s:%d: GRBL: ERROR: Worker read thread ecmcGrbl object NULL..\n",
            __FILE__, __FUNCTION__, __LINE__);
    return;
  }
  ecmcGrbl * grblObj = (ecmcGrbl*)obj;
  grblObj->doWriteWorker();
}

// Start worker for socket connect()
void f_worker_main(void *obj) {
  if(!obj) {
    printf("%s/%s:%d: GRBL: ERROR: Worker main thread ecmcGrbl object NULL..\n",
            __FILE__, __FUNCTION__, __LINE__);
    return;
  }
  ecmcGrbl * grblObj = (ecmcGrbl*)obj;
  grblObj->doMainWorker();
}

/** ecmc ecmcGrbl class
 * This object can throw: 
*/
ecmcGrbl::ecmcGrbl(char* configStr,
                   char* portName,
                   double exeSampleTimeMs)
         : asynPortDriver(portName,
                   1, /* maxAddr */
                   asynInt32Mask | asynFloat64Mask | asynFloat32ArrayMask |
                   asynFloat64ArrayMask | asynEnumMask | asynDrvUserMask |
                   asynOctetMask | asynInt8ArrayMask | asynInt16ArrayMask |
                   asynInt32ArrayMask | asynUInt32DigitalMask, /* Interface mask */
                   asynInt32Mask | asynFloat64Mask | asynFloat32ArrayMask |
                   asynFloat64ArrayMask | asynEnumMask | asynDrvUserMask |
                   asynOctetMask | asynInt8ArrayMask | asynInt16ArrayMask |
                   asynInt32ArrayMask | asynUInt32DigitalMask, /* Interrupt mask */
                   ASYN_CANBLOCK , /*NOT ASYN_MULTI_DEVICE*/
                   1, /* Autoconnect */
                   0, /* Default priority */
                   0) /* Default stack size */

                   {

  // Init  
  cfgDbgMode_           = 0;
  cfgAutoStart_         = 0;
  destructs_            = 0;
  executeCmd_           = 0;
  resetCmd_             = 0;
  haltCmd_              = 0;
  resumeCmd_            = 0;
  errorCode_            = 0;
  errorCodeOld_         = 0;
  exeSampleTimeMs_      = exeSampleTimeMs;
  cfgXAxisId_           = -1;
  cfgYAxisId_           = -1;
  cfgZAxisId_           = -1;
  cfgSpindleAxisId_     = -1;
  cfgAutoEnable_        = 0;
  grblInitDone_         = 0;
  autoStartDone_        = 0;
  timeToNextExeMs_      = 0;
  writerBusy_           = 1;
  spindleAcceleration_  = 0;
  unrecoverableError_   = 0;
  cfgAutoEnableTimeOutSecs_ = ECMC_PLUGIN_AUTO_ENABLE_TIME_OUT_SEC;
  grblCommandBufferIndex_ = 0;
  grblCommandBuffer_.clear();
  grblConfigBuffer_.clear();
  memset(&ecmcData_,0,sizeof(ecmcStatusData));
  
  if(!(grblConfigBufferMutex_ = epicsMutexCreate())) {
    throw std::runtime_error("GRBL: ERROR: Failed create mutex config buffer.");
  }
  
  if(!(grblCommandBufferMutex_ = epicsMutexCreate())) {
    throw std::runtime_error("GRBL: ERROR: Failed create mutex for command buffer.");
  }
  
  parseConfigStr(configStr); // Assigns all configs
  if (createParam("ENABLE", asynParamInt32, &enableParam_) != asynSuccess ||
      createParam("ENABLE_RB", asynParamInt32, &enableReadbackParam_) != asynSuccess) {
    throw std::runtime_error("GRBL: Cannot create enable parameters");
  }
  setIntegerParam(enableParam_, getPluginEnable());
  setIntegerParam(enableReadbackParam_, getPluginEnable());
  
  ecmcData_.xAxis.axisId       = cfgXAxisId_;
  ecmcData_.yAxis.axisId       = cfgYAxisId_;
  ecmcData_.zAxis.axisId       = cfgZAxisId_;
  ecmcData_.spindleAxis.axisId = cfgSpindleAxisId_;

  // global varaible in grbl  
  enableDebugPrintouts = cfgDbgMode_;

  //Check atleast one valid axis
  if(cfgXAxisId_<0 && cfgYAxisId_<0 && cfgZAxisId_<0 && cfgSpindleAxisId_<0) {
    throw std::out_of_range("GRBL: ERROR: No valid axis choosen.");
  }

  grblStopping = false;
  try {
    mainWorker_ = std::thread(f_worker_main, this);
    writeWorker_ = std::thread(f_worker_write, this);
  } catch (...) {
    shutdownWorkers();
    throw;
  }

  // wait for grblInitDone_!
  if(cfgDbgMode_) {
    printf("GRBL: INFO: Waiting for grbl init..");
  }

  while(!grblInitDone_) {      
    delay_ms(100);
    if(cfgDbgMode_) {
      printf(".");
    }
  }
  delay_ms(100);  
}

ecmcGrbl::~ecmcGrbl() {
  shutdownWorkers();
  epicsMutexDestroy(grblConfigBufferMutex_);
  epicsMutexDestroy(grblCommandBufferMutex_);
}

void ecmcGrbl::shutdownWorkers() {
  destructs_ = true;
  grblStopping = true;
  if (writeWorker_.joinable()) writeWorker_.join();
  if (mainWorker_.joinable()) mainWorker_.join();
}

void ecmcGrbl::parseConfigStr(char *configStr) {

  // check config parameters
  if (configStr && configStr[0]) {    
    char *pOptions = strdup(configStr);
    char *pThisOption = pOptions;
    char *pNextOption = pOptions;
    
    while (pNextOption && pNextOption[0]) {
      pNextOption = strchr(pNextOption, ';');
      if (pNextOption) {
        *pNextOption = '\0'; /* Terminate */
        pNextOption++;       /* Jump to (possible) next */
      }
      
      // ECMC_PLUGIN_DBG_PRINT_OPTION_CMD (1/0)
      if (!strncmp(pThisOption, ECMC_PLUGIN_DBG_PRINT_OPTION_CMD, strlen(ECMC_PLUGIN_DBG_PRINT_OPTION_CMD))) {
        pThisOption += strlen(ECMC_PLUGIN_DBG_PRINT_OPTION_CMD);
        cfgDbgMode_ = atoi(pThisOption);
      }
      
      // ECMC_PLUGIN_X_AXIS_ID_OPTION_CMD (1..ECMC_MAX_AXES)
      if (!strncmp(pThisOption, ECMC_PLUGIN_X_AXIS_ID_OPTION_CMD, strlen(ECMC_PLUGIN_X_AXIS_ID_OPTION_CMD))) {
        pThisOption += strlen(ECMC_PLUGIN_X_AXIS_ID_OPTION_CMD);
        cfgXAxisId_ = atoi(pThisOption);
      }

      // ECMC_PLUGIN_Y_AXIS_ID_OPTION_CMD (1..ECMC_MAX_AXES)
      if (!strncmp(pThisOption, ECMC_PLUGIN_Y_AXIS_ID_OPTION_CMD, strlen(ECMC_PLUGIN_Y_AXIS_ID_OPTION_CMD))) {
        pThisOption += strlen(ECMC_PLUGIN_Y_AXIS_ID_OPTION_CMD);
        cfgYAxisId_ = atoi(pThisOption);
      }

      // ECMC_PLUGIN_Z_AXIS_ID_OPTION_CMD (1..ECMC_MAX_AXES)
      if (!strncmp(pThisOption, ECMC_PLUGIN_Z_AXIS_ID_OPTION_CMD, strlen(ECMC_PLUGIN_Z_AXIS_ID_OPTION_CMD))) {
        pThisOption += strlen(ECMC_PLUGIN_Z_AXIS_ID_OPTION_CMD);
        cfgZAxisId_ = atoi(pThisOption);
      }

      // ECMC_PLUGIN_SPINDLE_AXIS_ID_OPTION_CMD (1..ECMC_MAX_AXES)
      if (!strncmp(pThisOption, ECMC_PLUGIN_SPINDLE_AXIS_ID_OPTION_CMD, strlen(ECMC_PLUGIN_SPINDLE_AXIS_ID_OPTION_CMD))) {
        pThisOption += strlen(ECMC_PLUGIN_SPINDLE_AXIS_ID_OPTION_CMD);
        cfgSpindleAxisId_ = atoi(pThisOption);
      }

      // Optional processing enable; preserve the historical enabled default.
      if (!strncmp(pThisOption, "ENABLE=", 7)) {
        pluginEnabled_.store(atoi(pThisOption + 7) != 0, std::memory_order_relaxed);
      }

      // ECMC_PLUGIN_AUTO_ENABLE_AT_START_OPTION_CMD
      if (!strncmp(pThisOption, ECMC_PLUGIN_AUTO_ENABLE_AT_START_OPTION_CMD, strlen(ECMC_PLUGIN_AUTO_ENABLE_AT_START_OPTION_CMD))) {
        pThisOption += strlen(ECMC_PLUGIN_AUTO_ENABLE_AT_START_OPTION_CMD);
        cfgAutoEnable_ = atoi(pThisOption);
      }

      // ECMC_PLUGIN_AUTO_START_OPTION_CMD
      if (!strncmp(pThisOption, ECMC_PLUGIN_AUTO_START_OPTION_CMD, strlen(ECMC_PLUGIN_AUTO_START_OPTION_CMD))) {
        pThisOption += strlen(ECMC_PLUGIN_AUTO_START_OPTION_CMD);
        cfgAutoStart_ = atoi(pThisOption);
      }

      pThisOption = pNextOption;
    }    
    free(pOptions);
  }
}

// Main program for grbl client (interaction with grbl, configs and g-code)
void ecmcGrbl::doWriteWorker() {
  // simulate serial connection here (need mutex)
  std::string reply = "";
  if(cfgDbgMode_){
    printf("%s:%s:%d\n",__FILE__,__FUNCTION__,__LINE__);
  }
  
  while(!destructs_) {
    // Wait for grbl startup string before send comamnds"['$' for help]" 
    // basically flush buffer
  
    if(cfgDbgMode_){
      printf("GRBL: INFO: Wait for startup\n");
    }

    while (!destructs_ && grblReadReply() != ECMC_GRBL_REPLY_START) {
        delay_ms(2);
    }
  
    if (destructs_) return;
    if(cfgDbgMode_){
      printf("GRBL: INFO: Ready for commands\n");
    }
  
    if(cfgDbgMode_){
      printf("GRBL: INFO: Wait for IOC state RUN \n");
    }
    // wait for epics state
    while(!destructs_ && getEcmcEpicsIOCState()!=16 && getEcmcEpicsIOCState()!=29) {
      delay_ms(2);
    }
    delay_ms(2);

    if (destructs_) return;
    // Write configs (blocks)     
    if(cfgDbgMode_){
      printf("GRBL: INFO: Configuration start\n");
    }    
    if(!applyConfigsSuccess()) {
      return; // Something went seriously wrong, kill thread
    }
    
    // All configs done above
    writerBusy_ = false;
    
    if(cfgAutoStart_ && pluginEnabled_) {
      setExecute(0);
      setExecute(1);
    }

    while(!destructs_) {
      // wait for execute
      if( !pluginEnabled_ || !executeCmd_ || !grblInitDone_ || ecmcData_.error) {
        delay_ms(2);
        continue;
      }

      // Execute auto enable
      if( cfgAutoEnable_) {
        if(cfgDbgMode_){
          printf("GRBL: INFO: auto enable\n");
        }
        if (!autoEnableAxesSuccess()) {
          setExecute(0);
          writerBusy_ = false;
          continue;
        }
      }
      // Write g-code commands
      if(cfgDbgMode_){
        printf("GRBL: INFO: Start load g-code\n");
      }
      if(!WriteGCodeSuccess()) {
        return;  // Something went seriously wrong, kill thread
      }
      executeCmd_ = 0;
      writerBusy_ = false;
    }
  }
}

bool ecmcGrbl::applyConfigsSuccess() {
     // Apply configs
    int index = 0;
    while(!destructs_ && index < grblConfigBuffer_.size()) {
      epicsMutexLock(grblConfigBufferMutex_);
      std::string commandRaw = grblConfigBuffer_[index];
      epicsMutexUnlock(grblConfigBufferMutex_);
      std::string command = commandRaw.substr(0, commandRaw.find(ECMC_CONFIG_FILE_COMMENT_CHAR));

      if(command.length() == 0) {
        index++;
        continue;
      }

      //Write command (will block untill written)
      grblWriteCommand(command);
      
      // will block untill answer
      grblReplyType replyStat = grblReadReply();

      if (destructs_) return false;
      if(replyStat != ECMC_GRBL_REPLY_OK) {
        errorCode_ = ECMC_PLUGIN_CONFIG_ERROR_CODE;
        printf("GRBL: ERROR: Plugin suspended due to configuration failed on command %s\n",command.c_str());
        printf("GRBL: ERROR: Restart of IOC needed.\n");
        unrecoverableError_ = 1;
        setExecute(0);
        return false;  
      }

      index++;
    }
  return true;
}

bool ecmcGrbl::autoEnableAxesSuccess() {

  if(ecmcData_.allEnabled) {
    return true;
  }

  if(cfgAutoEnable_ && !errorCode_) {
    setAllAxesEnable(1);
  }

  int loopCounter = 0;
  while(!destructs_ && !ecmcData_.allEnabled && loopCounter < 100) {
    delay_ms(cfgAutoEnableTimeOutSecs_*10); //*1000/100
    loopCounter++;
  }
  if(loopCounter >= 100 && !ecmcData_.allEnabled) {
    errorCode_ = ECMC_PLUGIN_AUTO_ENABLE_TIMEOUT_ERROR_CODE;
  }
  return ecmcData_.allEnabled;
}

bool ecmcGrbl::WriteGCodeSuccess() {
  //printf("START WRITE G_CODE!\n");
  while(!destructs_) {
    //printf("grblCommandBuffer_.size() %d grblCommandBufferIndex_ %d executeCmd_  %d ecmcData_.allEnabled %d\n",grblCommandBuffer_.size(), grblCommandBufferIndex_,executeCmd_ ,ecmcData_.allEnabled);
    if( (grblCommandBuffer_.size() > grblCommandBufferIndex_) 
         && executeCmd_ && ecmcData_.allEnabled) {      
      epicsMutexLock(grblCommandBufferMutex_);
      std::string commandRaw = grblCommandBuffer_[grblCommandBufferIndex_];
      epicsMutexUnlock(grblCommandBufferMutex_);
      std::string command = commandRaw.substr(0, commandRaw.find(ECMC_CONFIG_FILE_COMMENT_CHAR));
      //printf("commandRaw");
      if(command.length() == 0) {
        grblCommandBufferIndex_++;
        continue;
      }

      //Write command (will block untill written)
      grblWriteCommand(command);
      
      // will block untill answer
      grblReplyType replyStat = grblReadReply();

      if (destructs_) return false;
      if(replyStat != ECMC_GRBL_REPLY_OK) {
        errorCode_ = ECMC_PLUGIN_GRBL_COMMAND_ERROR_CODE;
        // stop motion
        setExecute(0);
        setReset(0);
        setReset(1);
        setReset(0);
        printf("GRBL: ERROR: Grbl reply not OK (motion stopped)\n");
        grblCommandBufferIndex_ = 0;
        return false;  // for loop
      }
      
      grblCommandBufferIndex_++;
    }
    else {
      //printf("GRBL: INFO: No more commands in buffer!!!\n");
      if( ( (grblCommandBufferIndex_ >= grblCommandBuffer_.size()) || !executeCmd_) && grblInitDone_) {
        writerBusy_ = 0;        
        return true;  // code executed once
      }

      // Wait for right condition to start
      delay_ms(5);
    }
  }
  return true;
}

void ecmcGrbl::grblWriteCommand(std::string command) {
  // Both file-loaded and IOC shell commands require a line terminator.
  if (command.empty() || (command.back() != '\n' && command.back() != '\r')) {
    command += '\n';
  }
  // wait for grbl
  while(!destructs_ && serial_get_rx_buffer_available() < command.size()) {
    //printf("WAITING for free in buffer %d %d\n",serial_get_rx_buffer_available(),strlen(command.c_str()+1));
    delay_ms(10);
  }
  if (destructs_) return;
  ecmc_write_command_serial(strdup(command.c_str()));
  if(cfgDbgMode_){
    printf("GRBL: INFO: Write command (command[%d] = %s)\n",
           grblCommandBufferIndex_,
           command.c_str());
  }
}

 grblReplyType ecmcGrbl::grblReadReply() {
  std::string reply = "";

  // Wait for reply!
  while(!destructs_) {
    while(!destructs_ && serial_get_tx_buffer_count()==0) {
      delay_ms(1);      
    }
    if (destructs_) return ECMC_GRBL_REPLY_ERROR;
    char c = ecmc_get_char_from_grbl_tx_buffer();
    reply += c;
    if(c == '\n'&& reply.length() > 1) {
      if(reply.find(ECMC_PLUGIN_GRBL_GRBL_OK_STRING) != std::string::npos) {            
        if(cfgDbgMode_){
          printf("GRBL: INFO: Reply OK (%s)\n",reply.c_str());
        }
        return ECMC_GRBL_REPLY_OK;        
      } else if(reply.find(ECMC_PLUGIN_GRBL_GRBL_ERR_STRING) != std::string::npos) {
        if(cfgDbgMode_){
          printf("GRBL: ERROR: Reply ERROR, (%s)\n", reply.c_str());
        }
        return ECMC_GRBL_REPLY_ERROR;
      } else if(reply.find(ECMC_PLUGIN_GRBL_GRBL_STARTUP_STRING) != std::string::npos ) {
        if(cfgDbgMode_){
          printf("GRBL: INFO: Ready for commands: %s\n",reply.c_str());
        }
        return ECMC_GRBL_REPLY_START;
      } else {
        // keep waiting (no break)            
        if(cfgDbgMode_){
          printf("GRBL: INFO: Reply non protocol related: %s\n",reply.c_str());
        }
        return ECMC_GRBL_REPLY_NON_PROTOCOL;
      }
    }
  }
  return ECMC_GRBL_REPLY_NON_PROTOCOL;
}

// Main grbl worker (copied from grbl main.c)
void ecmcGrbl::doMainWorker() {
  if(cfgDbgMode_){
    printf("%s:%s:%d\n",__FILE__,__FUNCTION__,__LINE__);
  }
  
  // Initialize system upon power-up.
  serial_init();             // Setup serial baud rate and interrupts
  ecmc_init_file();          // create and clear file (simulated eeprom)
  settings_restore(0b1111);  // restore all to defaults
  settings_init();           // Load Grbl settings from EEPROM
  stepper_init();            // Configure stepper pins and interrupt timers
  system_init();             // Configure pinout pins and pin-change interrupt
  memset(sys_position,0,sizeof(sys_position)); // Clear machine position.
  //sei(); // Enable interrupts
  // Initialize system state.
  #ifdef FORCE_INITIALIZATION_ALARM
    // Force Grbl into an ALARM state upon a power-cycle or hard reset.
    sys.state = STATE_ALARM;
  #else
    sys.state = STATE_IDLE;
  #endif
  
  // Check for power-up and set system alarm if homing is enabled to force homing cycle
  // by setting Grbl's alarm state. Alarm locks out all g-code commands, including the
  // startup scripts, but allows access to settings and internal commands. Only a homing
  // cycle '$H' or kill alarm locks '$X' will disable the alarm.
  // NOTE: The startup script will run after successful completion of the homing cycle, but
  // not after disabling the alarm locks. Prevents motion startup blocks from crashing into
  // things uncontrollably. Very bad.
  #ifdef HOMING_INIT_LOCK
    if (bit_istrue(settings.flags,BITFLAG_HOMING_ENABLE)) { sys.state = STATE_ALARM; }
  #endif
   // Grbl initialization loop upon power-up or a system abort. For the latter, all processes
  // will return to this loop to be cleanly re-initialized.
  for(;;) {
    if(destructs_) {
      return;
    }
    // Reset system variables.
    uint8_t prior_state = sys.state;
    memset(&sys, 0, sizeof(system_t)); // Clear system struct variable.
    sys.state = prior_state;
    sys.f_override = DEFAULT_FEED_OVERRIDE;  // Set to 100%
    sys.r_override = DEFAULT_RAPID_OVERRIDE; // Set to 100%
    sys.spindle_speed_ovr = DEFAULT_SPINDLE_SPEED_OVERRIDE; // Set to 100%
		memset(sys_probe_position,0,sizeof(sys_probe_position)); // Clear probe position.
    sys_probe_state = 0;
    sys_rt_exec_state = 0;
    sys_rt_exec_alarm = 0;
    sys_rt_exec_motion_override = 0;
    sys_rt_exec_accessory_override = 0;

    // Reset Grbl primary systems.
    serial_reset_read_buffer(); // Clear serial read buffer
    gc_init(); // Set g-code parser to default state
    spindle_init();
    coolant_init();    
    limits_init(); //Why is this function not working...
    probe_init();
    plan_reset(); // Clear block buffer and planner variables
    st_reset(); // Clear stepper subsystem variables.

    // Sync cleared gcode and planner positions to current system position.
    plan_sync_position();
    gc_sync_position();

    // Print welcome message. Indicates an initialization has occured at power-up or with a reset.
    report_init_message();

    // ready for commands through serial interface
    grblInitDone_ = 1;
    protocol_main_loop();
    if(destructs_) {
      return;
    }
    if(cfgDbgMode_){
      printf("GRBL: INFO: Resetting (after protocol_main_loop())...\n");
    }
    delay_ms(1);
  }
}

int ecmcGrbl::setAllAxesEnable(int enable) {
  if (enable && !pluginEnabled_) return ECMC_PLUGIN_GRBL_BUSY_WARNING_CODE;

  if(ecmcData_.xAxis.axisId >= 0) {
     setAxisEnable(ecmcData_.xAxis.axisId, enable);
  }
  if(ecmcData_.yAxis.axisId >= 0 ) {
    setAxisEnable(ecmcData_.yAxis.axisId, enable);
  }
  if(ecmcData_.zAxis.axisId >= 0 ) {
    setAxisEnable(ecmcData_.zAxis.axisId, enable);
  }
  if(ecmcData_.spindleAxis.axisId >= 0) {
    setAxisEnable(ecmcData_.spindleAxis.axisId, enable);
  }
  return 0;
}

int ecmcGrbl::getAllAxesEnabled() {
  return ecmcData_.allEnabled;
}  

bool ecmcGrbl::getEcmcAxisLimitBwd(int ecmcAxisId) {
  int lim = 0;
  getAxisLimitSwitchBwd(ecmcAxisId,&lim);
  return lim == 1;
}

bool ecmcGrbl::getEcmcAxisLimitFwd(int ecmcAxisId) {
  int lim = 0;
  getAxisLimitSwitchFwd(ecmcAxisId,&lim);
  return lim == 1;
}

bool  ecmcGrbl::getEcmcAxisEnabled(int ecmcAxisId) {
  int ena=0;
  getAxisEnabled(ecmcAxisId, &ena);
  return ena;
}

int  ecmcGrbl::getEcmcAxisTrajSource(int ecmcAxisId) {
  int source = ECMC_DATA_SOURCE_INTERNAL;
  getAxisTrajSource(ecmcAxisId,&source);
  return source;
}

double  ecmcGrbl::getEcmcAxisActPos(int axis) {
  double pos=0;
  getAxisEncPosAct(axis,
                   &pos);
  return pos;
}

void ecmcGrbl::preExeAxes() {

  preExeAxis(ecmcData_.xAxis,X_AXIS);
  preExeAxis(ecmcData_.yAxis,Y_AXIS);
  preExeAxis(ecmcData_.zAxis,Z_AXIS);

  // Kill everything if limit switch violation
  if(executeCmd_ || stepperInterruptEnable) {
    giveControlToEcmcIfNeeded();
  }
}

void ecmcGrbl::preExeAxis(ecmcAxisStatusData ecmcAxisData, int grblAxisId) {
  if(ecmcAxisData.axisId < 0) {
    return;
  }
  
  syncAxisPosition(ecmcAxisData, grblAxisId);  
}

void ecmcGrbl::giveControlToEcmcIfNeeded() {

  // An incoming controller fault must stop GRBL, but must not be
  // converted into a new, latched GRBL limit-switch error.
  const bool limitViolation = !ecmcData_.allLimitsOK && ecmcData_.allLimitsOKOld;
  if(limitViolation || (!ecmcData_.errorOld && ecmcData_.error)) {

    if(ecmcData_.xAxis.axisId >= 0) {
      if(ecmcData_.xAxis.trajSource == ECMC_DATA_SOURCE_EXTERNAL) {
        setAxisTrajSource(ecmcData_.xAxis.axisId,ECMC_DATA_SOURCE_INTERNAL);
        stopMotion(ecmcData_.xAxis.axisId,0);
      }
    }

    if(ecmcData_.yAxis.axisId >= 0) {
      if(ecmcData_.yAxis.trajSource == ECMC_DATA_SOURCE_EXTERNAL) {
        setAxisTrajSource(ecmcData_.yAxis.axisId,ECMC_DATA_SOURCE_INTERNAL);
        stopMotion(ecmcData_.yAxis.axisId,0);
      }
    }

    if(ecmcData_.zAxis.axisId >= 0) {
      if(ecmcData_.zAxis.trajSource == ECMC_DATA_SOURCE_EXTERNAL) {
        setAxisTrajSource(ecmcData_.zAxis.axisId,ECMC_DATA_SOURCE_INTERNAL);
        stopMotion(ecmcData_.zAxis.axisId,0);
      }
    }

    // Stop spindle
    if(ecmcData_.spindleAxis.axisId >= 0) {
      setAxisTargetVel(ecmcData_.spindleAxis.axisId, 0);
      stopMotion(ecmcData_.spindleAxis.axisId,0);
    }

    // Halt grbl and stop motion (even though should be handled by ecmc)
    setExecute(0);
    setHalt(0);
    setHalt(1);
    
    if (limitViolation) {
      errorCode_ = ECMC_PLUGIN_LIMIT_SWITCH_VIOLATION_ERROR_CODE;
    }

    // Also reset for safety (avoid autoenable)
    cfgAutoStart_         = 0; 
  }
}

void ecmcGrbl::syncAxisPosition(ecmcAxisStatusData ecmcAxisData, int grblAxisId) {
  
  // sync positions when not enabled
  if(!ecmcAxisData.enabled || ecmcAxisData.trajSource == ECMC_DATA_SOURCE_INTERNAL) {
    sys_position[grblAxisId] = (int32_t)(double(settings.steps_per_mm[grblAxisId])*ecmcAxisData.actpos);
    plan_sync_position();
    gc_sync_position();
  }
}

// prepare for rt here  
int ecmcGrbl::enterRT() {
  // readback spindleAcceleration_
  if(cfgSpindleAxisId_ >= 0) {
    double acc = 0;
    int errorCode = getAxisAcceleration(cfgSpindleAxisId_,
                                        &acc);
    if(errorCode) {
      errorCode_ = errorCode;            
      return errorCode;
    }

    if(acc <= 0) {
      errorCode_ = ECMC_PLUGIN_SPINDLE_ACC_ERROR_CODE;
      return errorCode_;
    }

    ecmcData_.spindleAxis.acceleration = acc;                 
  }
  return 0;
}

// Get data from ecmc and check enabled and limits
void   ecmcGrbl::readEcmcStatus(int ecmcError) {

  ecmcData_.errorOld       = ecmcData_.error;
  ecmcData_.error          = ecmcError;
  ecmcData_.allLimitsOKOld = ecmcData_.allLimitsOK;
  ecmcData_.allEnabled     = true;
  ecmcData_.allLimitsOK    = true;

  if(ecmcData_.xAxis.axisId >= 0) {
     ecmcData_.xAxis.enabled    = getEcmcAxisEnabled(cfgXAxisId_);
     ecmcData_.xAxis.limitBwd   = getEcmcAxisLimitBwd(cfgXAxisId_);
     ecmcData_.xAxis.limitFwd   = getEcmcAxisLimitFwd(cfgXAxisId_);
     ecmcData_.xAxis.error      = getAxisError(cfgXAxisId_);
     ecmcData_.xAxis.actpos     = getEcmcAxisActPos(cfgXAxisId_);
     ecmcData_.xAxis.trajSource = getEcmcAxisTrajSource(cfgXAxisId_);
     ecmcData_.allEnabled       = ecmcData_.allEnabled &&
                                  ecmcData_.xAxis.enabled;
     ecmcData_.allLimitsOK      = ecmcData_.allLimitsOK &&
                                  ecmcData_.xAxis.limitBwd && 
                                  ecmcData_.xAxis.limitFwd;
  }

  if(ecmcData_.yAxis.axisId >= 0) {
     ecmcData_.yAxis.enabled    = getEcmcAxisEnabled(cfgYAxisId_);
     ecmcData_.yAxis.limitBwd   = getEcmcAxisLimitBwd(cfgYAxisId_);
     ecmcData_.yAxis.limitFwd   = getEcmcAxisLimitFwd(cfgYAxisId_);
     ecmcData_.yAxis.error      = getAxisError(cfgYAxisId_);
     ecmcData_.yAxis.actpos     = getEcmcAxisActPos(cfgYAxisId_);
     ecmcData_.yAxis.trajSource = getEcmcAxisTrajSource(cfgYAxisId_);
     ecmcData_.allEnabled       = ecmcData_.allEnabled &&
                                  ecmcData_.yAxis.enabled;
     ecmcData_.allLimitsOK      = ecmcData_.allLimitsOK &&
                                  ecmcData_.yAxis.limitBwd && 
                                  ecmcData_.yAxis.limitFwd;
  }

  if(ecmcData_.zAxis.axisId >= 0) {
     ecmcData_.zAxis.enabled    = getEcmcAxisEnabled(cfgZAxisId_);
     ecmcData_.zAxis.limitBwd   = getEcmcAxisLimitBwd(cfgZAxisId_);
     ecmcData_.zAxis.limitFwd   = getEcmcAxisLimitFwd(cfgZAxisId_);
     ecmcData_.zAxis.error      = getAxisError(cfgZAxisId_);
     ecmcData_.zAxis.actpos     = getEcmcAxisActPos(cfgZAxisId_);
     ecmcData_.zAxis.trajSource = getEcmcAxisTrajSource(cfgZAxisId_);
     ecmcData_.allEnabled       = ecmcData_.allEnabled &&
                                  ecmcData_.zAxis.enabled;
     ecmcData_.allLimitsOK      = ecmcData_.allLimitsOK &&
                                  ecmcData_.zAxis.limitBwd && 
                                  ecmcData_.zAxis.limitFwd;
  }

  if(ecmcData_.spindleAxis.axisId >= 0) {
     ecmcData_.spindleAxis.enabled    = getEcmcAxisEnabled(cfgSpindleAxisId_);
     ecmcData_.spindleAxis.limitBwd   = getEcmcAxisLimitBwd(cfgSpindleAxisId_);
     ecmcData_.spindleAxis.limitFwd   = getEcmcAxisLimitFwd(cfgSpindleAxisId_);
     ecmcData_.spindleAxis.error      = getAxisError(cfgSpindleAxisId_);
     ecmcData_.spindleAxis.actpos     = getEcmcAxisActPos(cfgSpindleAxisId_);
     ecmcData_.spindleAxis.trajSource = getEcmcAxisTrajSource(cfgSpindleAxisId_);    
     ecmcData_.allEnabled             = ecmcData_.allEnabled &&
                                        ecmcData_.spindleAxis.enabled;
     ecmcData_.allLimitsOK            = ecmcData_.allLimitsOK &&
                                        ecmcData_.spindleAxis.limitBwd && 
                                        ecmcData_.spindleAxis.limitFwd;
  }
}

// grb realtime thread!!!  
int  ecmcGrbl::grblRTexecute(int ecmcError) {
  // Consume requests in the ECMC thread, never in the asyn worker.
  if (enableRequest_.load(std::memory_order_relaxed) >= 0) {
    const int pending = enableRequest_.exchange(-1);
    if (pending >= 0) setPluginEnable(pending);
  }
  if (!pluginEnabled_.load(std::memory_order_relaxed)) return 0;

  if((getEcmcEpicsIOCState()!=16 && getEcmcEpicsIOCState()!=29) || !grblInitDone_ || unrecoverableError_) {
    return 0;
  }
  
  // Read all ecmc data
  readEcmcStatus(ecmcError);
  
  // Error handling
  if(((ecmcData_.errorOld == 0 && ecmcData_.error > 0) ||
     (errorCode_ > 0 && errorCodeOld_ == 0)) && (executeCmd_ || stepperInterruptEnable)) {
    setHalt(0);
    setHalt(1);

    // Stop spindle
    if(ecmcData_.spindleAxis.axisId >= 0) {
      setAxisTargetVel(ecmcData_.spindleAxis.axisId, 0);
      stopMotion(ecmcData_.spindleAxis.axisId,0);
    }

    setExecute(0);
    // Error is available via grbl_get_error(); avoid console I/O in RT.    
    errorCodeOld_ = errorCode_;
    giveControlToEcmcIfNeeded();
    return errorCode_;
  }

  // auto start
  if (!autoStartDone_) {
    if(cfgAutoStart_ && !ecmcData_.error && !errorCode_) {
      setExecute(1);
      autoStartDone_ = 1;
    }
  }

  errorCodeOld_ = errorCode_;
  
  preExeAxes();

  if (grblInitDone_ && ecmcData_.allEnabled &&
      !grbl_rt::advance(timeToNextExeMs_, exeSampleTimeMs_,
                        ecmc_grbl_main_rt_thread)) {
    // Invalid timing or excessive step work: relinquish motion, latch fault.
    setExecute(0);
    setHalt(0);
    setHalt(1);
    cfgAutoStart_ = 0;
    const int axes[] = {cfgXAxisId_, cfgYAxisId_, cfgZAxisId_};
    for (int axis : axes) {
      if (axis >= 0 && getEcmcAxisTrajSource(axis) == ECMC_DATA_SOURCE_EXTERNAL) {
        setAxisTrajSource(axis, ECMC_DATA_SOURCE_INTERNAL);
        stopMotion(axis, 0);
      }
    }
    if (cfgSpindleAxisId_ >= 0) {
      setAxisTargetVel(cfgSpindleAxisId_, 0);
      stopMotion(cfgSpindleAxisId_, 0);
    }
    unrecoverableError_ = 1;
    errorCode_ = ECMC_PLUGIN_GRBL_GENERAL_ERROR_CODE;
    return errorCode_;
  }
  //update setpoints
  postExeAxes();
  return errorCode_;
}

void ecmcGrbl::postExeAxis(ecmcAxisStatusData ecmcAxisData, int grblAxisId) {
  if(ecmcAxisData.axisId >= 0) {
    setAxisExtSetPos(ecmcAxisData.axisId,double(sys_position[grblAxisId])/double(settings.steps_per_mm[grblAxisId]));
  }
}

void ecmcGrbl::postExeAxes() {
  postExeAxis(ecmcData_.xAxis,X_AXIS);
  postExeAxis(ecmcData_.yAxis,Y_AXIS);
  postExeAxis(ecmcData_.zAxis,Z_AXIS);

  
  if(ecmcData_.spindleAxis.axisId >= 0) {
    setAxisTargetVel(ecmcData_.spindleAxis.axisId,(double)sys.spindle_speed);
    if(sys.spindle_speed!=0) {
      moveVelocity(cfgSpindleAxisId_,
                   (double)sys.spindle_speed,
                   ecmcData_.spindleAxis.acceleration,
                   ecmcData_.spindleAxis.acceleration);      
    }
  }
}

// trigg start of g-code
// Called from the ECMC PLC thread. Disable only when idle and all mapped
// axes are disabled; never freeze an active trajectory.
int ecmcGrbl::setPluginEnable(int enable) {
  if (enable) {
    if (unrecoverableError_) return ECMC_PLUGIN_GRBL_GENERAL_ERROR_CODE;
    if (!pluginEnabled_) {
      timeToNextExeMs_ = 0;
      pluginEnabled_ = true;
    }
    return 0;
  }
  if (!pluginEnabled_) return 0;
  if (getBusy() || executeCmd_) return ECMC_PLUGIN_GRBL_BUSY_WARNING_CODE;
  const int axes[] = {cfgXAxisId_, cfgYAxisId_, cfgZAxisId_, cfgSpindleAxisId_};
  for (int axis : axes) {
    if (axis >= 0 && getEcmcAxisEnabled(axis))
      return ECMC_PLUGIN_GRBL_BUSY_WARNING_CODE;
  }
  pluginEnabled_ = false;
  return 0;
}

asynStatus ecmcGrbl::writeInt32(asynUser *user, epicsInt32 value) {
  if (user->reason == enableParam_) {
    if (value != 0 && value != 1) return asynError;
    setIntegerParam(enableParam_, value);
    enableRequest_.store(value);
    return asynSuccess;
  }
  if (user->reason == enableReadbackParam_) return asynError;
  return asynPortDriver::writeInt32(user, value);
}

asynStatus ecmcGrbl::readInt32(asynUser *user, epicsInt32 *value) {
  if (user->reason == enableReadbackParam_) {
    *value = getPluginEnable();
    return asynSuccess;
  }
  return asynPortDriver::readInt32(user, value);
}

int ecmcGrbl::getPluginEnable() {
  return pluginEnabled_ ? 1 : 0;
}

int ecmcGrbl::setExecute(int exe) {
  if (exe && !pluginEnabled_) return ECMC_PLUGIN_GRBL_BUSY_WARNING_CODE;
  if(getParserBusy() && exe && !executeCmd_) {
    return ECMC_PLUGIN_GRBL_BUSY_WARNING_CODE;
  }

  if(!executeCmd_ && exe) {
    grblCommandBufferIndex_ = 0;
    writerBusy_ = 1;
  }

  executeCmd_ = exe;
  return 0;
}

int ecmcGrbl::setHalt(int halt) {
  if(!haltCmd_ && halt) {
    system_set_exec_state_flag(EXEC_FEED_HOLD);
  }
  haltCmd_ = halt;
  return 0;
}

int ecmcGrbl::setResume(int resume) {
  if(!resumeCmd_ && resume) {
   system_set_exec_state_flag(EXEC_CYCLE_START);
  }
  resumeCmd_ = resume;
  return 0;
}

int ecmcGrbl::setReset(int reset) {
  if(!resetCmd_ && reset) {
    mc_reset();
  }
  grblInitDone_ = 0;
  resetCmd_ = reset;
  return 0;
}

int ecmcGrbl::getBusy() {
  return (getEcmcEpicsIOCState()!=16 && getEcmcEpicsIOCState()!=29) || writerBusy_ || stepperInterruptEnable || !grblInitDone_;
}

int ecmcGrbl::getParserBusy() {
  bool stateOK = getEcmcEpicsIOCState()==16 || getEcmcEpicsIOCState()==29;
  return !stateOK || writerBusy_ || !grblInitDone_;
}

int ecmcGrbl::getCodeRowNum() {
  return grblCommandBufferIndex_;
}

int ecmcGrbl::getError() {
  return errorCode_;
}

void ecmcGrbl::resetError() {
  if(cfgDbgMode_){
    printf("GRBL: INFO: Error reset cmd\n");
  }
  errorCode_ = 0;
  errorCodeOld_ = 0;
}

void ecmcGrbl::addCommand(std::string command) {
  if(cfgDbgMode_){
    printf("%s:%s:%d:command %s\n",__FILE__,__FUNCTION__,__LINE__,command.c_str());
  }

    // ignore comments
  std::string commandStrip = command.substr(0, command.find(ECMC_CONFIG_FILE_COMMENT_CHAR));
  if (commandStrip.length()==0) {
    return;
  }

  epicsMutexLock(grblCommandBufferMutex_);  
  grblCommandBuffer_.push_back(commandStrip.c_str());
  epicsMutexUnlock(grblCommandBufferMutex_);
  if(cfgDbgMode_){
    printf("%s:%s:%d: GRBL: INFO: Buffer size %d\n",
           __FILE__,__FUNCTION__,__LINE__,grblCommandBuffer_.size());
  }
}

void ecmcGrbl::loadGCodeFile(std::string fileName, int append) {
  if(cfgDbgMode_){
    printf("%s:%s:%d: file %s, append %d\n",__FILE__,__FUNCTION__,__LINE__,fileName.c_str(),append);
  }

  std::ifstream file;
  file.open(fileName);
  if (!file.good()) {
    if(cfgDbgMode_){
      printf("%s:%s:%d: GRBL: ERROR: File not found: %s (0x%x)\n",
             __FILE__,__FUNCTION__,__LINE__,fileName.c_str(),ECMC_PLUGIN_LOAD_FILE_ERROR_CODE);
    }
    errorCode_ = ECMC_PLUGIN_LOAD_FILE_ERROR_CODE;
    throw std::runtime_error("Error: File not found.");
    return;
  }
  
  // Clear buffer (since not append)
  if(!append) {
    setExecute(0);
    epicsMutexLock(grblCommandBufferMutex_);  
    grblCommandBuffer_.clear();
    epicsMutexUnlock(grblCommandBufferMutex_);
  }

  std::string line, lineNoComments;

  while (std::getline(file, line)) {
    if(line.length()>0) {
      addCommand(line);
    }
  }
}

void  ecmcGrbl::addConfig(std::string command) {
  
  if(cfgDbgMode_){
    printf("%s:%s:%d:command %s\n",__FILE__,__FUNCTION__,__LINE__,command.c_str());
  }
    
  if (getEcmcEpicsIOCState() == 16) {
    printf("%s:%s:%d: GRBL: ERROR: Configuration can only be applied during startup:(0x%x)\n",
        __FILE__,__FUNCTION__,__LINE__,ECMC_PLUGIN_CONFIG_ERROR_CODE);
    return;
  }

  // ignore comments
  std::string commandStrip = command.substr(0, command.find(ECMC_CONFIG_FILE_COMMENT_CHAR));
  if (commandStrip.length()==0) {
    return;
  }

  std::size_t found = commandStrip.find(ECMC_CONFIG_GRBL_CONFIG_CHAR);
  if (found==std::string::npos) {
    printf("%s:%s:%d: GRBL: ERROR: Configuration command not valid (0x%x)\n",
        __FILE__,__FUNCTION__,__LINE__,ECMC_PLUGIN_CONFIG_ERROR_CODE);
    return;
  }

  commandStrip+='\n';

  epicsMutexLock(grblConfigBufferMutex_);

  grblConfigBuffer_.push_back(commandStrip.c_str());
  epicsMutexUnlock(grblConfigBufferMutex_);
  if(cfgDbgMode_){
    printf("%s:%s:%d: GRBL: INFO: Buffer size %d\n",
           __FILE__,__FUNCTION__,__LINE__,grblConfigBuffer_.size());
  }
}

void ecmcGrbl::loadConfigFile(std::string fileName, int append) {

  if(cfgDbgMode_){
    printf("%s:%s:%d: file %s, append %d\n",__FILE__,__FUNCTION__,__LINE__,fileName.c_str(),append);
  }

  std::ifstream file;
  file.open(fileName);
  if (!file.good()) {
    if(cfgDbgMode_){
      printf("%s:%s:%d: GRBL: ERROR: File not found: %s (0x%x)\n",
             __FILE__,__FUNCTION__,__LINE__,fileName.c_str(),ECMC_PLUGIN_LOAD_FILE_ERROR_CODE);
    }
    errorCode_ = ECMC_PLUGIN_LOAD_FILE_ERROR_CODE;
    throw std::runtime_error("Error: File not found.");
    return;
  }
  
  // Clear buffer (since not append)
  if(!append) {
    setExecute(0);
    epicsMutexLock(grblConfigBufferMutex_);  
    grblConfigBuffer_.clear();
    epicsMutexUnlock(grblConfigBufferMutex_);
  }

  std::string line, lineNoComments;

  while (std::getline(file, line)) {
    if(line.length()>0) {
      addConfig(line);
    }
  }
}
