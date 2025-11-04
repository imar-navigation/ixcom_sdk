/*.*******************************************************************
 FILENAME: xcom_client.cpp
 **********************************************************************
 *  PROJECT: iXCOM_SDK
 *
 *
 *---------------------------------------------------------------------
 * 	Copyright 2022, iMAR Navigation
 *---------------------------------------------------------------------
 * 	MODULE DESCRIPTION:
 *
 ---------------------------------------------------------------------*/
#include <iostream>
#include <ixcom/command_handler.h>
#include <ixcom/ixcom.h>
#include <ixcom/message_handler.h>
#include <ixcom/parameter_handler.h>
#include <ixcom/response_handler.h>
#include <ixcom/tcp_client.h>
using XComMessages = xcom::MessageHandler<XCOMmsg_GNSSSOL, XCOMmsg_GNSSTIME, XCOMmsg_SYSSTAT>;
using XComParameters = xcom::ParameterHandler<XCOMParDAT_SYSSTAT, XCOMParSYS_PRJNUM, XCOMParDAT_VEL, XCOMParEKF_OUTLIER>;
class XComMsgHandler : public XComMessages, XComParameters, xcom::CommandHandler, xcom::ResponseHandler {
public:
    explicit XComMsgHandler(xcom::XComState& state)
        : XComMessages(&state),
          XComParameters(&state),
          xcom::CommandHandler(&state),
          xcom::ResponseHandler(&state),
          _xcom(state) {}
    ~XComMsgHandler() override = default;
private:
    xcom::XComState& _xcom;
    bool _init_done = false;
    uint32_t _sysstat_mode = 0;
    bool _ekf_rejectionmask_set = false;
    void handle_xcom_msg(const XCOMmsg_GNSSSOL& msg) noexcept override {
        auto t = xcom::XComState::get_timestamp(msg);
        std::cout << "GNSSSOL received: tow: " << t << ", " << std::to_string(msg.sats_tracked) << " sats tracked, " << std::to_string(msg.sats_used) << " sats used\n";
    }
    void handle_xcom_msg(const XCOMmsg_GNSSTIME& msg) noexcept override {
        std::cout << "global status from GNSSTIME msg: " << std::to_string(msg.footer.global_status.value) << "\n";
        auto t = xcom::XComState::get_timestamp(msg);
        std::cout << "GNSSTIME received: tow: " << t << ", GNSS time status: " << msg.utc_status << "\n";
    }
    void handle_xcom_msg(const XCOMmsg_SYSSTAT& msg) noexcept override {
        std::cout << "sysstat mode: " << std::to_string(_sysstat_mode) << "\n";
        if(_sysstat_mode == 0){
            set_sysstat_mode();
        }
        auto data = xcom::XComState::process_msg_sysstat(_xcom.get_payload(), _xcom.get_payload_length());
        if(data.has_value()) {
            std::cout << "global status from SYSSTAT msg: " << std::to_string(data.value().global_status.value) << "\n";
            std::cout << "ALIGNMODE (from global status) from SYSSTAT msg: " << std::to_string(data.value().global_status.bits.ALIGNMODE) << "\n";
            if(data.value().status_remaining_aligntime.has_value()) {
                printf("Remaining alignment time: %lf\n", data.value().status_remaining_aligntime.value());
            }
            if(data.value().status_imu.has_value()) {
                std::cout << "imu status: " << std::to_string(data.value().status_imu.value()) << "\n";
            }
            if(data.value().status_gnss.has_value()) {
                std::cout << "gnss status: " << std::to_string(data.value().status_gnss.value()) << "\n";
            }
            if(data.value().status_ekfaiding.has_value()) {
                std::cout << "ekf aiding status lo: " << std::to_string(data.value().status_ekfaiding.value().lo.value) << "\n";
                std::cout << "ekf aiding status hi " << std::to_string(data.value().status_ekfaiding.value().hi.value) << "\n";
                std::cout << "ExtPosUpd: " << std::to_string(data.value().status_ekfaiding.value().hi.bits.EXTPOS_UPD) << "\n";
                std::cout << "POSLLH_UPDATE: " << std::to_string(data.value().status_ekfaiding.value().lo.bits.POSLLH_UPDATE) << "\n";
            }
        }
    }
    void handle_command(uint16_t cmd_id, std::size_t frame_len, uint8_t* frame) noexcept override {
        std::cout << "Command received" << "\n";
    }
    void handle_xcom_param(const XCOMParDAT_SYSSTAT& param) {
        if(param.mode == (_sysstat_mode |
                        PARDAT_SYSSTAT_MASK_IMU |
                        PARDAT_SYSSTAT_MASK_GNSS |
                        PARDAT_SYSSTAT_MASK_REMALIGNTIME |
                        PARDAT_SYSSTAT_MASK_EKFAIDING)) {
            std::cout << "sysstat mode ok" << "\n";
            _sysstat_mode = param.mode;
        } else {
            std::cout << "setting sysstat mode" << "\n";
            set_sysstat_mode();
        }
    }
    void handle_xcom_param(const XCOMParSYS_PRJNUM& param) noexcept override {
        std::cout << "Project Number: " << param.payload << "\n";
    }
    void handle_xcom_param(const XCOMParDAT_VEL& param) noexcept override {
        XCOM_PARDAT_VEL_Mode vel_mode = static_cast<XCOM_PARDAT_VEL_Mode>(param.mode);
        if(vel_mode != XCOM_PARDAT_VEL_Mode::XCOM_PARDAT_VEL_BODY) {
            std::cout << "setting INS velocity frame type to BODY" << "\n";
            auto p_set = _xcom.get_generic_param<XCOMParDAT_VEL>();
            p_set.param_header.param_id = XCOMPAR_PARDAT_VEL;
            p_set.param_header.is_request = XCOMpar_action::XCOM_PAR_SET;
            p_set.mode = XCOM_PARDAT_VEL_Mode::XCOM_PARDAT_VEL_BODY;
            _xcom.send_message(p_set);
            // doublecheck
            _xcom.send_message(_xcom.get_generic_param<XCOMParDAT_VEL>());
        } else {
            std::cout << "INS velocity frame type is set to BODY" << "\n";
        }
    }
    void handle_xcom_param(const XCOMParEKF_OUTLIER& param) noexcept override {
        std::cout << "EKF Outlier Rejection Mode: " << std::to_string(param.mode) << "\n";
        if(!_ekf_rejectionmask_set) {
            _ekf_rejectionmask_set = true;
            uint32_t set_mask = PAREKF_OUTLIER_MODEMASK_HEIGHT | PAREKF_OUTLIER_MODEMASK_MAGFIELD;
            auto p_set = _xcom.get_generic_param<XCOMParEKF_OUTLIER>();
            p_set.param_header.is_request = XCOMpar_action::XCOM_PAR_SET;
            p_set.mask = set_mask;
            // reset outlier rejection mode with:
            // p_set.mask = 0xffffffff;
            // p_set.mode = 0xffffffff;
            _xcom.send_message(p_set);
            // doublecheck
            _xcom.send_message(_xcom.get_generic_param<XCOMParEKF_OUTLIER>());
        }
    }
    void handle_response(XCOMResp response) noexcept override {
        if(response == XCOMResp::OK) {
            if(!_init_done) {
                // clear all
                auto cmd_clearall = _xcom.get_xcomcmd_clearall();
                _xcom.send_message(cmd_clearall);
                // add gnsssol
                auto cmd_add_gnsssol = _xcom.get_xcomcmd_enablelog(XCOM_MSGID_GNSSSOL, XComLogTrigger::XCOM_CMDLOG_TRIG_EVENT, 1);
                _xcom.send_message(cmd_add_gnsssol);
                // add gnsstime
                auto cmd_add_gnsstime = _xcom.get_xcomcmd_enablelog(XCOM_MSGID_GNSSTIME, XComLogTrigger::XCOM_CMDLOG_TRIG_EVENT, 1);
                _xcom.send_message(cmd_add_gnsstime);
                // add sysstat
                auto cmd_add_sysstat = _xcom.get_xcomcmd_enablelog(XCOM_MSGID_SYSSTAT, XComLogTrigger::XCOM_CMDLOG_TRIG_SYNC, 100);
                _xcom.send_message(cmd_add_sysstat);
                // get a parameter
                _xcom.send_message(_xcom.get_generic_param<XCOMParSYS_PRJNUM>());
                _xcom.send_message(_xcom.get_generic_param<XCOMParDAT_VEL>());
                _xcom.send_message(_xcom.get_generic_param<XCOMParEKF_OUTLIER>());
            }
            _init_done = true;
        } else {
            std::cerr << "Invalid response received --> forced shutdown" << "\n";
            _xcom.set_rc(xcom::XComState::ReturnCode::InvalidResponse);
            _xcom.forced_exit();
        }
    }
    void set_sysstat_mode() {
        auto p_set = _xcom.get_generic_param<XCOMParDAT_SYSSTAT>();
        p_set.param_header.param_id = XCOMPAR_PARDAT_SYSSTAT;
        p_set.param_header.is_request = XCOMpar_action::XCOM_PAR_SET;
        p_set.mode = _sysstat_mode |
                PARDAT_SYSSTAT_MASK_IMU |
                PARDAT_SYSSTAT_MASK_GNSS |
                PARDAT_SYSSTAT_MASK_REMALIGNTIME |
                PARDAT_SYSSTAT_MASK_EKFAIDING;

        _xcom.send_message(p_set);
        // doublecheck
        _xcom.send_message(_xcom.get_generic_param<XCOMParDAT_SYSSTAT>());
        // get_generic_param sets the ID and XCOMpar_action::XCOM_PAR_GET as default value
        // auto p_get = _xcom.get_generic_param<XCOMParDAT_SYSSTAT>();
        // p_get.param_header.param_id = XCOMPAR_PARDAT_SYSSTAT;
        // _xcom.send_message(p_get);
    }
};

int main(int argc, char *argv[]) {
    xcom::XComState xcom;
    if(!xcom.initialize()) {
        std::cerr << "Unable to initialize xcom state object" << "\n";
        return EXIT_FAILURE;
    }
    // connect to device
    xcom::TcpClient tcp_client("192.168.1.30", 3000);
    // define input source
    xcom::XcomClientReader tcp_reader(tcp_client);
    if(!tcp_reader.initialize()) {
        std::cerr << "Unable to initialize tcp_reader" << "\n";
        return EXIT_FAILURE;
    }
    // define output source (optional)
    xcom::XcomClientWriter tcp_writer(tcp_client);
    if(!tcp_writer.initialize()) {
        std::cerr << "Unable to initialize tcp_writer" << "\n";
        return EXIT_FAILURE;
    }
    XComMsgHandler msg_handler(xcom);
    xcom.set_reader(&tcp_reader);
    xcom.set_writer(&tcp_writer);
    xcom.disable_forwarding();
    uint16_t channel = 0;
    bool exit = false;
    while(!exit) {
        const auto cmd_open = xcom.get_xcomcmd_open(channel);
        tcp_writer.write(reinterpret_cast<const uint8_t *>(&cmd_open), sizeof(cmd_open));
        const auto rc = xcom.process();
        if(rc == xcom::XComState::ReturnCode::InvalidResponse) {
            channel++;
            std::cerr << "Client error. Tying next channel: " << channel << "\n";
            if(channel >= 32) {
                channel = 0;
            }
            if(!tcp_reader.initialize()) {
                perror("timeout: ");
                return EXIT_FAILURE;
            }
        } else {
            exit = true;
        }
    }
    std::cerr << "Unable to find a free XCOM channel" << "\n";
    return EXIT_FAILURE;
}
