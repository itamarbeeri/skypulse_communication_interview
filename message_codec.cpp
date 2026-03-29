#include <string>
#include <unordered_map>
#include <stdexcept>
#include <pair>
#include <vector>
#include "mavlink" // assume it is already exist, and has class Malvik

using std::string;
using std::unordered_map;
using std::vector;

const uint8_t VERSION = 1;
string MESSAGE_ID = mavlink.MAVLINK_MSG_ID_DATA32;
const uint8_t DATA_OFFSET = 0;
const uint8_t AUTHENTICATION_OFFSET = 30;
const uint16_t AUTHENTICATION_KEY = 0xABCD;
const uint8_t MAX_PARAMS = (AUTHENTICATION_OFFSET - 4) / 4 ;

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
    uint8_t source_id;
    uint8_t destination_id;
    uint8_t version;
    unordered_map<string, int> params;

    SignalMessage(Signal signal,
        uint8_t source_id = 0,
        uint8_t destination_id = 0,
        uint8_t version = VERSION,
        /* using const refrance, so params is safe from changes*/
        const unordered_map<string, int> &params) :
        signal(signal),
        source_id(source_id),
        destination_id(destination_id),
        version(version), params(move(params)) {}

    int getattr(string &name) {
        auto it = params.find(name);
        if (it == params.end()) {
            throw std::runtime_error("getattr: didnt find name"); 
        }
        return it->second;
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

    // < is little-endian, B is Byte, 4 Bytes in total.
    buffer[DATA_OFFSET] = signal_message.version;
    buffer[DATA_OFFSET + 1] = signal_message.source_id;
    buffer[DATA_OFFSET + 2] = signal_message.destination_id;
    buffer[DATA_OFFSET + 3] = static_cast<uint8_t>(signal_message.signal);

    // < is little-endian, H is 2 Bytes
    buffer[AUTHENTICATION_OFFSET] = (AUTHENTICATION_KEY) & 0xFF;
    buffer[AUTHENTICATION_OFFSET + 1] = (AUTHENTICATION_KEY >> 8) & 0xFF;

    auto it = SIGNAL_SCHEMAS.find(signal_message.signal);
    if (it = SIGNAL_SCHEMAS.end()) {
        throw std::runtime_error("no matchig scheme dor signal " << signal_message.signal);
    }

    vector<string> parameter_list = it->second;
    if (parameter_list.size() > MAX_PARAMS) {
        throw std::runtime_error("signal too large, " << parameter_list.size() << " > " << MAX_PARAMS);
    }

    for (int i = 0; i < parameter_list.size(); i++) {
        int offset = DATA_OFFSET + 4 + i * 4; // stacking vals (int = 4 bytes) into the buffer
        int val = signal_message.getattr(parameter_list[i]);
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
        (raw_data[AUTHENTICATION_OFFSET + 1] >> 8);
    
    if (received_key != AUTHENTICATION_KEY) {
        return nullptr;
    }

    uint8_t version = raw_data[DATA_OFFSET];
    uint8_t src_id = raw_data[DATA_OFFSET + 1];
    uint8_t dest_id = raw_data[DATA_OFFSET + 2];
    uint8_t sig_id = raw_data[DATA_OFFSET + 3];

    if (sig_id > Signal::GO_TO || sig_id < 0) {
        throw std::runtime_error("invalid sig_id");
    }

    Signal sig = static_cast<Signal>(sig_id);

    unordered_map<string, int> params;

    auto it = SIGNAL_SCHEMAS.find[sig];
    if (it = SIGNAL_SCHEMAS.end()) {
        throw std::runtime_error("invalid sig");
    }

    vector<string> schema = it->second;
    for (int i = 0; i < schema.size(); i++) {
        int offset = DATA_OFFSET + 4 + (i * 4);
        val |= static_cast<int>(raw_data[offset]);
        val |= static_cast<int>(raw_data[offset + 1]) << 8;
        val |= static_cast<int>(raw_data[offset + 2]) << 16;
        val |= static_cast<int>(raw_data[offset + 3]) << 24;
        params[schema[i]] = val;
    }

    return make_unique<SignalMessage>(sig, src_id, dest_id, version, params);
    
}