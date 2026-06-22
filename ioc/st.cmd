#!../../target/debug/kinetix_ioc
#============================================================
# st.cmd — ADKinetix IOC startup script (epics-rs port)
#
# Default (simulation) backend. Build with `--features pvcam` and a
# host that has the PVCAM SDK for the real camera.
#
# Usage (ioc is a default feature, no flag needed):
#   cargo run --bin kinetix_ioc -- ioc/st.cmd
#============================================================

# Environment
epicsEnvSet("PREFIX", "KINETIX1:")
epicsEnvSet("CAM",    "cam1:")
epicsEnvSet("PORT",   "KINETIX1")
epicsEnvSet("QSIZE",  "20")
epicsEnvSet("XSIZE",  "3200")
epicsEnvSet("YSIZE",  "3200")
epicsEnvSet("NCHANS", "2048")
epicsEnvSet("CBUFFS", "500")
epicsEnvSet("NELEMENTS", "10240000")
epicsEnvSet("EPICS_DB_INCLUDE_PATH", "$(ADCORE)/db")

# Create the Kinetix driver:
#   ADKinetixConfig(deviceIndex, portName, maxSizeX, maxSizeY,
#                   dataType, maxBuffers, maxMemory)
ADKinetixConfig(0, "$(PORT)", $(XSIZE), $(YSIZE), 0, 0, 500000000)

# Load the standard areaDetector base records...
dbLoadRecords("$(ADCORE)/db/ADBase.template", "P=$(PREFIX),R=$(CAM),PORT=$(PORT),ADDR=0,TIMEOUT=1")
# ...and the Kinetix-specific records.
dbLoadRecords("$(ADKINETIX)/db/ADKinetix.template", "P=$(PREFIX),R=$(CAM),PORT=$(PORT),ADDR=0,TIMEOUT=1")

# Load all common plugins (includes image1 StdArrays).
< $(ADCORE)/ioc/commonPlugins.cmd

# iocInit is called automatically by IocApplication after this script completes.
#
# Example interactive commands:
#   dbl                                  # List all PVs
#   dbpf KINETIX1:cam1:Acquire 1         # Start acquisition
#   dbgf KINETIX1:cam1:ArrayCounter_RBV  # Read frame counter
#   dbgf KINETIX1:cam1:Temperature_RBV   # Read sensor temperature
#   asynReport 1                         # Show ports and plugins
