/*                    _
                     | |    Mobile Robot Programming Toolkit (MRPT)
 _ __ ___  _ __ _ __ | |_
| '_ ` _ \| '__| '_ \| __|          https://www.mrpt.org/
| | | | | | |  | |_) | |_
|_| |_| |_|_|  | .__/ \__|     https://github.com/MRPT/mrpt/
               | |
               |_|

 Copyright (c) 2005-2026, Individual contributors, see AUTHORS file
 See: https://www.mrpt.org/Authors - All rights reserved.
 SPDX-License-Identifier: BSD-3-Clause
*/

#pragma once

#include <mrpt/comms/CSerialPort.h>
#include <mrpt/containers/circular_buffer.h>
#include <mrpt/hwdrivers/CGenericSensor.h>
#include <mrpt/io/CFileOutputStream.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/obs_frwds.h>
#include <mrpt/poses/CPoint3D.h>
#include <mrpt/system/COutputLogger.h>
#include <mrpt/typemeta/TEnumType.h>

namespace mrpt::hwdrivers
{
/** \brief Reads GPS/GNSS receiver data from a serial port or any input stream
 * and parses it into mrpt::obs::CObservationGPS observations.
 *
 * Supports NMEA 0183, Novatel OEM6 binary, and an AUTO-detect mode.
 * The serial port is opened on the first call to CGenericSensor::initialize();
 * alternatively, an external stream can be bound via bindStream() to parse
 * data from a TCP socket, file, or memory buffer.
 *
 * Produced observations are of type mrpt::obs::CObservationGPS.
 *
 * \note Verbose debug output is enabled by setting the environment variable
 * MRPT_HWDRIVERS_VERBOSE=1 or by calling CGenericSensor::enableVerbose(true).
 *
 * A class capable of reading GPS/GNSS/GNSS+IMU receiver data, from a serial
 * port or from any input stream,
 *  and \b parsing the ASCII/binary stream into indivual messages \b stored in
 * mrpt::obs::CObservationGPS objects.
 *
 * Typical input streams are serial ports or raw GPS log files. By default, the
 * serial port selected by CGPSInterface::setSerialPortName()
 * or as set in the configuration file will be open upon call to
 * CGenericSensor::initialize().
 * Alternatively, an external stream can be bound with
 * CGPSInterface::bindStream() before calling CGenericSensor::initialize().
 * This feature can be used to parse commands from a file, a TCP/IP stream, a
 * memory block, etc.
 *
 * The parsers in the enum type CGPSInterface::PARSERS are supported as
 * parameter `parser` in the
 * configuration file below or in method CGPSInterface::setParser():
 *  - `NONE`: Do not try to parse the messages into CObservation's. Only useful
 * if combined with `raw_dump_file_prefix`
 *  - `AUTO`: Try to automatically identify the format of incoming data.
 *  - `NMEA` (NMEA 0183, ASCII messages): Default parser. Supported frames:
 * GGA, RMC,... See full list of messages in children of
 * mrpt::obs::gnss::gnss_message
 *  - `NOVATEL_OEM6` (Novatel OEM6, binary frames): Supported frames:
 * BESTPOS,... Note that receiving a correct IONUTC msg is required for a
 * correct timestamping of subsequent frames. See full list of messages in
 * children of mrpt::obs::gnss::gnss_message
 *
 * See available parameters below, and an example config file for
 * rawlog-grabber
 * [here](https://github.com/MRPT/mrpt/blob/develop/modules/mrpt_data/config_files/rawlog-grabber/gps.ini)
 *
 *  \code
 *  PARAMETERS IN THE ".INI"-LIKE CONFIGURATION STRINGS:
 * -------------------------------------------------------
 * [supplied_section_name]
 *
 *  # Serial port configuration:
 *  COM_port_WIN = COM3
 *  COM_port_LIN = ttyUSB0
 *  baudRate     = 4800   // The baudrate of the communications (typ. 4800 or
 * 9600 bauds)
 *
 *  # (Default:true) Whether to append the GNSS message type to CObservation
 * `sensorLabel` field
 *  sensor_label_append_msg_type = true
 *
 *  # Select a parser for GNSS data:
 *  # Up-to-date list of supported parsers available in
 * https://reference.mrpt.org/devel/classmrpt_1_1hwdrivers_1_1_c_g_p_s_interface.html
 *  parser =  AUTO
 *
 *  # If uncommented and non-empty, raw binary/ascii data received from the
 * serial port will be also dumped
 *  # into a file named after this prefix, plus date/time and extension `.gps`.
 *  #raw_dump_file_prefix = RAWGPS
 *
 *  # 3D position (and orientation, for GNSS+IMUs) of the sensed point (antenna
 * phase center) relative to the vehicle/robot frame:
 *  pose_x       = 0      // (meters)
 *  pose_y       = 0
 *  pose_z       = 0
 *  pose_yaw     = 0      // (deg)
 *  pose_pitch   = 0
 *  pose_roll    = 0
 *
 *  # Optional: list of custom commands to be sent to the GNSS receiver to set
 * it up.
 *  # An arbitrary number of commands can be defined, but their names must be
 * "setup_cmd%d" starting at "1".
 *  # Commands will be sent by index order. Binary commands instead of ASCII
 * strings can be set programmatically, not from a config file.
 *  # custom_cmds_delay   = 0.1   // (Default=0.1) Delay in seconds between
 * consecutive set-up commands
 *  # custom_cmds_append_CRLF = true    // (Default:true) Append "\r\n" to each
 * command
 *  # setup_cmd1 = XXXXX
 *  # setup_cmd2 = XXXXX
 *  # setup_cmd3 = XXXXX
 *
 *  # Optional: list of commands to be sent upon disconnection (e.g. object
 * destructor)
 *  # shutdown_cmd1 = XXXX
 *  # shutdown_cmd2 = XXXX
 *
 *  \endcode
 *
 * Note that the `customInit` field, supported in MRPT <1.4.0 will be still
 * parsed and obeyed, but since it has been superseded
 * by the new mechanism to establish set-up commands, it is no further
 * documented here.
 *
 *  The next picture summarizes existing MRPT classes related to GPS / GNSS
 * devices (CGPSInterface, CNTRIPEmitter, CGPS_NTRIP):
 *
 *  <div align=center> <img src="mrpt_gps_classes_usage.png"> </div>
 *
 * <b>VERSIONS HISTORY:</b>
 * - 09/JUN/2006: First version (JLBC)
 * - 04/JUN/2008: Added virtual methods for device-specific initialization
 * commands.
 * - 10/JUN/2008: Converted into CGenericSensor class (there are no inhirited
 * classes anymore).
 * - 07/DEC/2012: Added public static method to parse NMEA strings.
 * - 17/JUN/2014: Added GGA feedback.
 * - 01/FEB/2016: API changed for MTPT 1.4.0
 *
 *  \note Verbose debug info will be dumped to cout if the environment variable
 * "MRPT_HWDRIVERS_VERBOSE" is set to "1", or if you call
 * CGenericSensor::enableVerbose(true)
 *  \note
 *  \note <b>[API changed in MRPT 1.4.0]</b> mrpt::hwdrivers::CGPSInterface API
 * clean-up and made more generic so any stream can be used to parse GNSS
 * messages, not only serial ports.
 *
 * \sa CGPS_NTRIP, CNTRIPEmitter, mrpt::obs::CObservationGPS
 * \ingroup mrpt_hwdrivers_grp
 */
class CGPSInterface : public mrpt::system::COutputLogger, public CGenericSensor
{
  DEFINE_GENERIC_SENSOR(CGPSInterface)

 public:
  /** Read about parser selection in the documentation for CGPSInterface */
  enum PARSERS
  {
    NONE = -2,
    AUTO = -1,
    NMEA = 0,
    NOVATEL_OEM6
  };

  /** Default ctor */
  CGPSInterface();
  /** Dtor */
  ~CGPSInterface() override;

  void doProcess() override;  // See docs in parent class

  /** \brief Returns true if the GNSS link is alive, i.e. at least one message
   * has been received successfully. */
  bool isGPS_connected();

  /** \name Set-up and configuration
   * @{ */
  /** \brief Sets the serial port device name (e.g. "COM1", "ttyUSB0").
   * \param[in] COM_port The device name of the serial port.
   */
  void setSerialPortName(const std::string& COM_port);

  /** \brief Returns the currently configured serial port device name.
   * \return The device name as set by setSerialPortName().
   */
  std::string getSerialPortName() const;

  /** \brief Selects the GNSS message parser to use.
   * \param[in] parser One of the values in CGPSInterface::PARSERS.
   */
  void setParser(PARSERS parser);

  /** \brief Returns the currently selected GNSS parser.
   * \return The active parser identifier.
   */
  PARSERS getParser() const;

  /** This enforces the use of a given user stream, instead of trying to open
   * the serial port set in this class parameters.
   * \param[in] csExternalStream If not NULL, read/write operations to the
   * stream will be guarded by this critical section.
   * The stream object is not deleted. It is the user responsibility to keep
   * that object allocated during the entire life of this object.
   * \note Call before CGenericSensor::initialize()
   */
  void bindStream(
      const std::shared_ptr<mrpt::io::CStream>& external_stream,
      const std::shared_ptr<std::mutex>& csOptionalExternalStream = std::shared_ptr<std::mutex>());

  bool useExternalStream() const { return m_data_stream_is_external; }
  void setSetupCommandsDelay(const double delay_secs);
  double getSetupCommandsDelay() const;

  void setSetupCommands(const std::vector<std::string>& cmds);
  const std::vector<std::string>& getSetupCommands() const;

  void setShutdownCommands(const std::vector<std::string>& cmds);
  const std::vector<std::string>& getShutdownCommands() const;

  void enableSetupCommandsAppendCRLF(const bool enable);
  bool isEnabledSetupCommandsAppendCRLF() const;

  void enableAppendMsgTypeToSensorLabel(bool enable) { m_sensorLabelAppendMsgType = enable; }

  /** If set to non-empty, RAW GPS serial data will be also dumped to a
   * separate file. */
  void setRawDumpFilePrefix(const std::string& filePrefix) { m_raw_dump_file_prefix = filePrefix; }
  [[nodiscard]] std::string getRawDumpFilePrefix() const { return m_raw_dump_file_prefix; }

  /** Send a custom data block to the GNSS device right now. Can be used to
  change its behavior online as needed.
  \return false on communication error */
  [[nodiscard]] bool sendCustomCommand(const void* data, size_t datalen);

  /** @} */

  [[nodiscard]] bool isAIMConfigured() { return m_topcon_AIMConfigured; }

  /** Parses one line of NMEA data from a GPS receiver, and writes the
   * recognized fields (if any) into an observation object.
   * Recognized frame types are those listed for the `NMEA` parser in the
   * documentation of CGPSInterface
   * \return true if some new data field has been correctly parsed and
   * inserted into out_obs
   */
  [[nodiscard]] static bool parse_NMEA(
      const std::string& cmd_line, mrpt::obs::CObservationGPS& out_obs, const bool verbose = false);

  /** Gets the latest GGA command or an empty string if no newer GGA command
   * was received since the last call to this method.
   * \param[in] reset If set to true, will empty the GGA cache so next calls
   * will return an empty string if no new frame is received.
   */
  [[nodiscard]] std::string getLastGGA(bool reset = true);

  using ptr_parser_t = bool (CGPSInterface::*)(size_t& out_minimum_rx_buf_to_decide);

  /** @name Parser implementations: each method must try to parse the first
   * bytes in the
   *  incoming buffer, and return false if the available data does not match
   * the expected format, so we must skip 1 byte and try again.
   * @{ */
  [[nodiscard]] bool implement_parser_NMEA(size_t& out_minimum_rx_buf_to_decide);
  [[nodiscard]] bool implement_parser_NOVATEL_OEM6(size_t& out_minimum_rx_buf_to_decide);
  /** @} */

 protected:
  /** Implements custom messages to be sent to the GPS unit just after
   * connection and before normal use.
   *  Returns false or raise an exception if something goes wrong. */
  bool OnConnectionEstablished();
  /** Like OnConnectionEstablished() for sending optional shutdown commands */
  bool OnConnectionShutdown();

  bool legacy_topcon_setup_commands();

  /** Typically a CSerialPort created by this class, but may be set
   * externally. */
  std::shared_ptr<mrpt::io::CStream> m_data_stream;
  std::shared_ptr<std::mutex> m_data_stream_cs;
  std::shared_ptr<std::mutex> m_data_stream_mine_cs = std::make_shared<std::mutex>();
  bool m_data_stream_is_external{false};
  /** Setup commands already sent over an externally-bound stream. */
  bool m_setup_cmds_sent{false};

  poses::CPose3D m_sensorPose;
  std::string m_customInit;

  /** See the class documentation at the top for expected parameters */
  void loadConfig_sensorSpecific(
      const mrpt::config::CConfigFileBase& configSource, const std::string& iniSection) override;

  /** If not empty, will send a cmd "set,/par/pos/pd/port,...". Example value:
   * "/dev/ser/b" */
  void setJAVAD_rtk_src_port(const std::string& s) { m_JAVAD_rtk_src_port = s; }

  /** Only used when "m_JAVAD_rtk_src_port" is not empty */
  void setJAVAD_rtk_src_baud(unsigned int baud) { m_JAVAD_rtk_src_baud = baud; }

  /** Only used when "m_JAVAD_rtk_src_port" is not empty: format of RTK
   * corrections: "cmr", "rtcm", "rtcm3", etc. */
  void setJAVAD_rtk_format(const std::string& s) { m_JAVAD_rtk_format = s; }
  /** Set Advanced Input Mode for the primary port.
    This can be used to send RTK corrections to the device using the same
   port that it's used for the commands.
    The RTK correction stream must be re-packaged into a special frame with
   prefix ">>" */
  bool setJAVAD_AIM_mode();

  /** Unset Advanced Input Mode for the primary port and use it only as a
   * command port. */
  bool unsetJAVAD_AIM_mode();

 private:
  /** Auxiliary buffer for readings */
  mrpt::containers::circular_buffer<uint8_t> m_rx_buffer;
  PARSERS m_parser{CGPSInterface::AUTO};
  std::string m_raw_dump_file_prefix;
  std::string m_COMname;
  /** Last error opening the serial port, so each one is reported once. */
  std::string m_last_open_error;
  int m_COMbauds{4800};
  bool m_sensorLabelAppendMsgType{true};
  bool m_GPS_comsWork{false};
  mrpt::system::TTimeStamp m_last_timestamp;
  mrpt::io::CFileOutputStream m_raw_output_file;
  double m_custom_cmds_delay{0.1};
  bool m_custom_cmds_append_CRLF{true};
  std::vector<std::string> m_setup_cmds;
  std::vector<std::string> m_shutdown_cmds;

  /** \name Legacy support for TopCon RTK configuration
   * @{ */
  /** If not empty, will send a cmd "set,/par/pos/pd/port,...". Example value:
   * "/dev/ser/b" */
  std::string m_JAVAD_rtk_src_port;
  /** Only used when "m_JAVAD_rtk_src_port" is not empty */
  unsigned int m_JAVAD_rtk_src_baud{0};
  /** Only used when "m_JAVAD_rtk_src_port" is not empty: format of RTK
   * corrections: "cmr", "rtcm", "rtcm3", etc. */
  std::string m_JAVAD_rtk_format;

  /** Use this mode for receive RTK corrections from a external source through
   * the primary port */
  bool m_topcon_useAIMMode{false};
  /** Indicates if the AIM has been properly set up. */
  bool m_topcon_AIMConfigured{false};
  /** The period in seconds which the data should be provided by the GPS */
  double m_topcon_data_period{0.2};
  /** Private auxiliary method. Raises exception on error. */
  void JAVAD_sendMessage(const char* str, bool waitForAnswer = true);
  /** @} */

  /** Returns true if the COM port is already open, or try to open it in other
   * case.
   * \return true if everything goes OK, or false if there are problems
   * opening the port. */
  bool tryToOpenTheCOM();

  /** Process data in "m_buffer" to extract GPS messages, and remove them from
   * the buffer. */
  void parseBuffer();

  /** Queue out now the messages in \a m_just_parsed_messages, leaving it
   * empty */
  void flushParsedMessagesNow();

  /** A private copy of the last received gps datum */
  mrpt::obs::CObservationGPS::Ptr m_parsed_messages = mrpt::obs::CObservationGPS::Create();

  /** Used in getLastGGA() */
  std::string m_last_GGA;
};  // end class
}  // namespace mrpt::hwdrivers
MRPT_ENUM_TYPE_BEGIN(mrpt::hwdrivers::CGPSInterface::PARSERS)
using namespace mrpt::hwdrivers;
MRPT_FILL_ENUM_MEMBER(CGPSInterface, NONE);
MRPT_FILL_ENUM_MEMBER(CGPSInterface, AUTO);
MRPT_FILL_ENUM_MEMBER(CGPSInterface, NMEA);
MRPT_FILL_ENUM_MEMBER(CGPSInterface, NOVATEL_OEM6);
MRPT_ENUM_TYPE_END()
