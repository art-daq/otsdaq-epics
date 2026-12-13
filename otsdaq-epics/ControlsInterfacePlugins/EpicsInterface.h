#ifndef _ots_EpicsInterface_h
#define _ots_EpicsInterface_h

#include <atomic>
#include <ctime>
#include <fstream>
#include <map>
#include <mutex>
#include <queue>
#include <set>
#include <thread>
#include <utility>
#include <vector>
#include "cadef.h"

#include <arpa/inet.h>
#include <dirent.h>
#include <errno.h>
#include <netdb.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#include <string>

#include <libpq-fe.h>

#include "otsdaq/SlowControlsCore/SlowControlsVInterface.h"

// clang-format off

struct dbr_ctrl_char;


namespace ots
{
class EpicsInterface;

struct PVHandlerParameters
{
	PVHandlerParameters(std::string pv, EpicsInterface* client)
	{
		pvName    = pv;
		webClient = client;
	}
	std::string     pvName;
	EpicsInterface* webClient;
};

struct PVAlerts
{
	PVAlerts(time_t t, const char* c, const char* d)
	{
		status   = c;
		severity = d;
		time     = t;
	}
	std::string status;
	std::string severity;
	time_t      time;
};

struct PVInfo
{
	PVInfo(chtype tmpChannelType)
	{
		channelType = tmpChannelType;
		dataCache.resize(circularBufferSize);
		for(int i = 0; i < circularBufferSize; i++)
		{
			std::pair<time_t, std::string> filler(0, "");
			dataCache[i] = filler;
		}
		// mostRecentBufferIndex = 0;
	}

	chid                 channelID    = NULL;
	PVHandlerParameters* parameterPtr = NULL;
	evid                 eventID      = NULL;
	chtype               channelType;
	std::string          pvValue;
	int                  circularBufferSize    = 10;  ///< Default Guess
	unsigned int         mostRecentBufferIndex = -1;
	std::vector<std::pair<time_t, std::string>>
		 dataCache;           ///< (10, std::pair<time_t, std::string> (0, ""));
	bool valueChange = true;  ///< so that it automatically reports the status when
							  ///< we open the viewer for the first time - get to see
							  ///< what is DC'd
	std::queue<PVAlerts> alerts;
	time_t               pvTime = 0;  ///< timestamp of the pv [s since epoch], 0 if not known
	//struct dbr_ctrl_char settings;
	struct dbr_ctrl_double settings;
	bool                 requested        = false;  ///< channel was created on demand, so the subscriptions are made when it connects
	bool                 settingsReceived = false;

};

///db connection
PGconn *dcsArchiveDbConn;
PGconn *dcsAlarmDbConn;
PGconn *dcsLogDbConn;
int dcsArchiveDbConnStatus_;
int dcsAlarmDbConnStatus_;
int dcsLogDbConnStatus_;

class EpicsInterface : public SlowControlsVInterface
{
  public:
	EpicsInterface(
		const std::string&       pluginType,
		const std::string&       interfaceUID,
		const ConfigurationTree& theXDAQContextConfigTree,
		const std::string&       controlsConfigurationPath);
	~EpicsInterface();

	static const std::string 				EPICS_NO_ALARM;
	static const std::string 				EPICS_INVALID_ALARM;
	static const std::string 				EPICS_MINOR_ALARM;
	static const std::string 				EPICS_MAJOR_ALARM;

	static const size_t 					MAX_CHART_POINTS; 	///< above this the history samples are reduced to buckets
	static const size_t 					CHART_BUCKET_COUNT;
	static const double 					SAMPLED_HISTORY_SECONDS; 	///< a longer history is read as samples at regular times
	static const size_t 					HISTORY_SAMPLE_COUNT; 		///< number of those times
	static const size_t 					MAX_ALERT_QUEUE_SIZE; 	///< status/severity changes kept in memory per pv
	static const time_t 					ARCHIVER_CHECK_PERIOD_S; 	///< the archiver check is repeated at most this often, see getArchiverStatusJSON()
	static const time_t 					ARCHIVE_MAX_DELAY_S; 		///< a changing pv must be archived within this delay

	void 									initialize				(void) override;
	void 									destroy					(void);

	std::vector<std::string>   				getChannelList			(void) override;
	std::string               				getList					(const std::string& format) override;
	void                       				subscribe				(const std::string& pvName) override;
	void                       				subscribeJSON			(const std::string& JSONpvList) override;
	void                       				unsubscribe				(const std::string& pvName) override;
	std::array<std::string, 4> 				getCurrentValue			(const std::string& pvName) override;
	std::array<std::string, 9> 				getSettings				(const std::string& pvName) override;
	std::vector<std::vector<std::string>> 	getChannelHistory		(const std::string& pvName, int startTime, int endTime) override;
	std::string 							getChannelHistoryJSON	(const std::string& pvName, double startTime, double endTime) override;
	std::string 							getAlarmHistoryJSON		(const std::string& type, const std::string& filter, size_t maxRows) override;
	std::string 							setChannelValue			(const std::string& pvName, const std::string& value) override;
	std::vector<std::vector<std::string>>	getLastAlarms			(const std::string& pvName) override;
	std::vector<std::vector<std::string>>	getAlarmsLog			(const std::string& pvName) override;
	std::vector<std::vector<std::string>>	checkAlarmNotifications	(void) override;
	std::vector<std::string> 				checkAlarm				(const std::string& pvName, bool ignoreMinor = false);

	void 									dbSystemLogin			(void);
	void 									dbSystemLogout			(void);

 private:
	void 									handleAlarmsForFSM		(const std::string& fsmTransitionName, ConfigurationTree LinkToAlarmsToMonitor);

 public:

	virtual void 							configure				(void) override;
	virtual void 							halt					(void) override { handleAlarmsForFSM("halt",		getSelfNode().getNode("LinkToHaltAlarmsToMonitorTable")); }
	virtual void 							pause					(void) override { handleAlarmsForFSM("pause",		getSelfNode().getNode("LinkToPauseAlarmsToMonitorTable")); }
	virtual void 							resume					(void) override { handleAlarmsForFSM("resume",		getSelfNode().getNode("LinkToResumeAlarmsToMonitorTable")); }
	virtual void 							start					(std::string /*runNumber*/) override  { handleAlarmsForFSM("start",getSelfNode().getNode("LinkToStartAlarmsToMonitorTable")); }
	virtual void 							stop					(void) override { handleAlarmsForFSM("stop",		getSelfNode().getNode("LinkToStopAlarmsToMonitorTable")); }

	/// States
	virtual bool 							running					(void) override { handleAlarmsForFSM("running",		getSelfNode().getNode("LinkToRunningAlarmsToMonitorTable")); sleep(1); return true;}
	///This is a workloop/thread, by default do nothing and end thread during running (Note: return true would repeat call)
	///
  private:
	void 									attachToContext			(void);
	std::string 							getArchivedChannelsJSON	(void); ///< see getList("JSONdetails")
	std::string 							getArchiverStatusJSON	(const std::string& parameters); ///< see getList("archiverStatus")
	std::string 							checkArchiver			(const std::vector<std::string>& pvNames, const std::string& engineURL);
	bool 									requestChannel			(const std::string& pvName);
	std::set<std::string> 					getAlarmChannelNames	(void);
	bool 									checkIfPVExists			(const std::string& pvName);
	void 									loadListOfPVs			(void);
	void 									getControlValues		(const std::string& pvName);
	void									createChannel			(const std::string& pvName);
	void 									destroyChannel			(const std::string& pvName);
	void 									subscribeToChannel		(const std::string& pvName, chtype subscriptionType);
	void 									cancelSubscriptionToChannel(const std::string& pvName);
	void 									readValueFromPV			(const std::string& pvName);
	void 									writePVValueToRecord	(const std::string& pvName, const std::string& pdata);
	//void writePVControlValueToRecord(std::string pvName, struct dbr_ctrl_char* pdata);
	void 									writePVControlValueToRecord(const std::string& pvName, struct dbr_ctrl_double* pdata);
	void 									writePVAlertToQueue		(const std::string& pvName, const char* status, const char* severity, time_t pvTime = 0);
	void 									readPVRecord			(const std::string& pvName);
	void 									debugConsole			(const std::string& pvName);
	static void								eventCallback			(struct event_handler_args eha);
	static void	     						eventCallbackAlarm	    (struct event_handler_args eha);
	static void 							staticChannelCallbackHandler(struct connection_handler_args cha);
	static void								accessRightsCallback	(struct access_rights_handler_args args);
	static void 							printChidInfo			(chid chid, const std::string& message);
	void        							channelCallbackHandler	(struct connection_handler_args& cha);
	void        							popQueue				(const std::string& pvName);

  private:
	//  std::map<chid, std::string> mapOfPVs_;
	std::map<std::string, PVInfo*> 			mapOfPVInfo_;
	int                            			status_;
	struct ca_client_context* 				caContext_ = NULL; 	///< Channel Access context created by the constructor, shared by all threads
	std::mutex 								pvDataMutex_; 		///< protects the values of all PVInfo, written by the Channel Access threads
	std::mutex 								requestChannelMutex_; 	///< protects the creation of channels on demand
	bool 									subscribeAllAtInit_ = false; ///< the switch between subscribing to all PVs at initialize() or on demand, see constructor
	std::string 							loginErrorMsg_;
	std::atomic<bool> 						pvListLoaded_{false}; 	///< mapOfPVInfo_ is complete, i.e. initialize() is done

	std::mutex 								archiverCheckMutex_; 	///< protects the archiver check members below
	std::string 							archiverStatusJSON_; 	///< result of the last archiver check
	time_t 									archiverCheckStartTime_ = 0;
	bool 									archiverCheckRunning_ = false;
};
// clang-format on
}  // namespace ots

#endif
