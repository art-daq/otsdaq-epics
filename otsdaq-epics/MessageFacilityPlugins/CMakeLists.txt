
# MessageFacility destination that signals the ots messages (e.g. the errors) with EPICS PVs
include(mfPlugin)
cet_build_plugin(OtsEpicsAlarm mfPlugin LIBRARIES REG
	messagefacility::MF_MessageLogger
	EPICS::ca
	EPICS::Com
  )

install_source()
