#include <string>
#include <unordered_map>
#include <any>
#include <stdexcept>
#include <pair>
#include <vector>
#include "mavlink" // assume it is already exist, and has class Malvik

using std::string;
using std::unordered_map;
using std::any;
using std::vector;

const int VERSION = 1;
string MESSAGE_ID = mavlink.MAVLINK_MSG_ID_DATA32;
const int DATA_OFFSET = 0;
const int AUTHENTICATION_OFFSET = 30;
const uint16_t AUTHENTICATION_KEY = 0xABCD;
const int MAX_PARAMS = (AUTHENTICATION_OFFSET - 4) / 4 ;

typedef enum {
    SANITY,
    PING,
    SNAPSHO,
    TAKEOFF,
    LAND,
    IDLE,
    HALT,
    SEEK,
    STREAM_ON,
    STREAM_OFF,
    TELEMETRY_ON,
    TELEMETRY_OFF,
    SET_TARGET,
    SET_TARGET_BY_PIXEL,
    INTERCEPT,
    INTERCEPT_PIXEL,
    ROTATE,
    GO_TO,
} Signal;

class SignalMessage {
public:
    Signal signal;
    int source_id;
    int destination_id;
    int version;
    unordered_map<string, any> params;

    SignalMessage(Signal signal,
        int source_id = 0,
        int destination_id = 0,
        int version = VERSION,
        const unordered_map<string, any> &params) :
        signal(signal),
        source_id(source_id),
        destination_id(destination_id),
        version(version), params(move(params)) {}

    any getattr(string &name) {
        auto it = params.find(name);
        if (it == params.end()) {
            throw std::runtime_error("getattr: didnt find name"); 
        }
        return it.second;
    } 
};

const unordered_map<Signal, vector<string>> SIGNAL_SCHEMAS {
    {TAKEOFF, {"height"}},
    {SET_TARGET, {"frame_id", "x_center", "y_center", "width", "height"}},
    {SET_TARGET_BY_PIXEL, {"frame_id", "x_pixel", "y_pixel"}},
    {INTERCEPT_PIXEL, {"frame_id", "x_pixel", "y_pixel"}},
    {ROTATE, {"yaw"}},
    {GO_TO, {"north", "east", "up"}}
};

Malvik build_malvik_message(SignalMessage &signal_message) {
    uint8_t buffer[32] = {0};
    int data[4] = {signal_message.version, signal_message.source_id, signal_message.destination_id, signal_message.signal};

    // < is little-endian, B is Byte
    for (int i = 0; i < 4; i++) {
        int offset = 4 * i;
        buffer[offset] = data[i] & 0xFF;
        buffer[offset + 1] = (data[i] >> 8) & 0xFF;
        buffer[offset + 2] = (data[i] >> 16) & 0xFF;
        buffer[offset + 3] = (data[i] >> 24) & 0xFF;
    }

    // < is little-endian, H is 2 Bytes
    buffer[AUTHENTICATION_OFFSET] = (AUTHENTICATION_KEY) & 0xFF;
    buffer[AUTHENTICATION_OFFSET + 1] = (AUTHENTICATION_KEY >> 8) & 0xFF;

    auto it = SIGNAL_SCHEMAS.find(signal_message.signal);
    if (it = SIGNAL_SCHEMAS.end()) {
        throw std::runtime_error("no matchig scheme dor signal " << signal_message.signal);
    }

    vector<string> parameter_list = it.second;
    if (parameter_list.size() > MAX_PARAMS) {
        throw std::runtime_error("signal too large, " << parameter_list.size() << " > " << MAX_PARAMS);
    }

    for (int i = 0; i < parameter_list.size(); i++) {
        int offset = 4 + i * 4;
        any val = signal_message.getattr(parameter_list[i]);
        for (int j = 0; j < sizeof(val); j++) {
            buffer[offset + j] = (val >> (8 * j)) & 0xFF;
        }
        
    }

    return MAVLink_data32_message(buffer); // assume it a real func which returns Malvic instance
}

uniqe_ptr<SignalMessage> parse_mavlink_message(Mavlink mav_msg) {
    if (mav_msg.source_id != mavlink.MAVLINK_MSG_ID_DATA32)
        return nullptr;

    unit8_t raw_data[32] = mav_msg.get_data();

    uint16_t received_key =
        raw_data[AUTHENTICATION_OFFSET] |
        (raw_data[AUTHENTICATION_OFFSET + 1] >> 0x1);
    
    if (received_key != AUTHENTICATION_KEY) {
        return nullptr;
    }

    int version = 0, src_id = 0, dest_id = 0, sig_id = 0;
    for (int i = 0; i < 4; i++) {
        int offset = i * 8;
        version |= ((raw_data[i] << (offset)) & 0xFF) >> i;
        src_id |= ((raw_data[4 + i] << (offset)) & 0xFF) >> i;
        dest_id |= ((dest_id[8 + i] << (offset)) & 0xFF) >> i; 
        sig_id |= ((dest_id[12 + i] << (offset)) & 0xFF) >> i;
    }

    if (sig_id > Signal::GO_TO || sig_id < 0) {
        throw std::runtime_error("invalid sig_id");
    }

    Signal sig = static_cast<Signal>(sig_id);

    unordered_map<string, any> params;

    auto it = SIGNAL_SCHEMAS.find[sig];
    if (it = SIGNAL_SCHEMAS.end()) {
        throw std::runtime_error("invalid sig");
    }

    vector<string> schema = it.second;
    for (int i = 0; i < schema.size(); i++) {
        // i is 4-Bytes
        uint32_t val = 0;
        for (int j = 0; j < 4; j++) {
            val |= ((raw_data[i] << (j * 8)) & 0xFF) >> j;
        }
        params[shema[i]] = val;
    }

    return make_uniqe<SignalMessage>(sig, src_id, dest_id, version, params);
    
}