# Load GRBL once, after configuring the mapped ECMC axes.
# Required: GRBL_CONFIG (at least one mapped axis).
# Optional: PLUGIN_ID (-1 = automatic assignment), GRBL_REPORT (default 0).
# Call explicitly after require ecmc_plugin_grbl.
epicsEnvSet("GRBL_PLUGIN_FILE","${ecmc_plugin_grbl_DIR}lib/${EPICS_HOST_ARCH}/libecmc_plugin_grbl.so")
ecmcIf("${PLUGIN_ID=-1}=-1")
  ${IF_TRUE}${SCRIPTEXEC} ${ecmccfg_DIR}loadPlugin.cmd "FILE=${GRBL_PLUGIN_FILE},CONFIG='${GRBL_CONFIG}',REPORT=${GRBL_REPORT=0}"
  ${IF_FALSE}${SCRIPTEXEC} ${ecmccfg_DIR}loadPlugin.cmd "PLUGIN_ID=${PLUGIN_ID},FILE=${GRBL_PLUGIN_FILE},CONFIG='${GRBL_CONFIG}',REPORT=${GRBL_REPORT=0}"
ecmcEndIf()
ecmcFileExist("ecmcGrbl.template",1,1)
dbLoadRecords("ecmcGrbl.template","P=${ECMC_PREFIX},PORT=PLUGIN.GRBL")
epicsEnvUnset(GRBL_PLUGIN_FILE)
