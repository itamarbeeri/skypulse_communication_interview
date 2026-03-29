#include <string>
#include <iostream>
#include <memory>
#include <unistd.h>
#include <thread>
#include <sched.h>
#include <sstream>
#include <list>
#include <queue>
#include <any>
#include <thread>
#include <chrono>
#include <shared_mutex>
#include <mutex>
#include "message_codec.cpp"

using std::string;
using std::cout;
using std::endl;
using std::cerr;
using std::shared_ptr;
using std::list;
using std::queue;
using std::any;
using std::thread;
using std::chrono::milliseconds;
using std::unique_ptr;

class BaseLogger {
    string info;
    string error;
public:
    virtual void info(const string& msg) {
        info = "[INFO] " + msg + "\n";
        cout << info;
    }
    virtual void error(const string& msg) {
        error = "[INFO] " + msg + "\n"; 
        cout << error;
    }
};

// has events:
class CustomLogger : public BaseLogger {
    string event;
public:
    void event(const std::string& msg) {
        event = "[EVENT] " + msg + "\n";
        cout << event;
    }
};

class LoggerWrapper {
private:
    shared_ptr<BaseLogger> _logger;

public:
    LoggerWrapper(shared_ptr<BaseLogger> logger = nullptr, 
                  string name = "") {
        if (logger) {
            _logger = logger;
        } else {
            _logger = std::make_shared<BaseLogger>(); 
        }
    }

    void event(const string& msg) {
        auto custom = std::dynamic_pointer_cast<CustomLogger>(_logger);
        if (custom) {
            custom->event(msg);
        } else {
            _logger->info(msg);
        }
    }

    shared_ptr<BaseLogger> operator->() {
        return _logger;
    }
};

string cpu_info_string() {
    try {
            std::stringstream ss;
            ss << "Process ID=" << getpid() 
            << " Thread ID=" << std::this_thread::get_id() 
            << " Core=" << sched_getcpu();
            
            return ss.str();
        }
        catch (const std::exception& e) {
            return "cant load process ID";
        }
}

list<SignalMessage> _drain_queue(queue<SignalMessage> &q) {
    list<SignalMessage> out;
    while (!q.empty()){
        out.push_back(std::move(q.front()));
        q.pop();
    }
    return out;
}

// nowait has no similar way in CPP, needs to make new class queue_thread_safe
void _push_queue(queue<SignalMessage> &q, SignalMessage &item) {
    q.push(std::move(item));
}

class ThreadingEvent {
    std::mutex mtx;
    std::condition_variable cv;
    bool flag = false;
public:
    void set() {
        std::lock_guard lock(mtx);
        flag = true;
        cv.notify_all();
    }
    bool is_set() {
        std::lock_guard lock(mtx);
        return flag;
    }
    void wait() {
        std::unique_lock lock(mtx);
        cv.wait(lock, [this] { return flag; });
    }
};

class CommunicationEndpoint{
    LoggerWrapper logger;
    int node_id;
    std::mutex signal_mutex;
    queue<SignalMessage> signal_queue;
    std::mutex telemetry_mutex;
    queue<SignalMessage> _telemetry_queue;
    mavlink link;
    ThreadingEvent stop_flag;
    thread thread;
    milliseconds sleep_time;
    
public:
    // constructor of class
    CommunicationEndpoint(...) : ... {...};

    void start() {
        if (thread.joinable()) {
            return;
        }
        stop_flag.clear();
        thread = thread(&CommunicationEndpoint::_listen_loop, this);
        logger.event("communication endpoint started.");
    }

    void send_signal(SignalMessage& signal_message) {

    }

    void send_telemetry (SignalMessage& data) {

    }

    list<SignalMessage>& get_signal_messages() {

    }

    list<uint8_t>& get_telemetry_messages() {

    }

    void _listen_loop() {
        while (!stop_flag.is_set()) {
            try {
                // should be a smart pointer, but dependes on class Malvink
                Mavlink mavlink_message = link.recv_match(true, 0.2);
            }
            catch (const std::exception& e) {
                if (stop_flag.is_set())
                    return;
                continue;
            }

            if (!mavlink_message)
                continue;
            
            if (malvink_message.get_msgID() == MASSAGE_ID) {
                logger.info("received signal message:" + malvink_message.get_msgID())

                unique_ptr<SignalMessage> signal_message_ptr = parse_mavlink_message(mavlink_message);
                if (signal_message_ptr == nullptr)
                    continue;
                
                if (signal_message_ptr->destination_id < 0 || signal_message_ptr->destination_id > node_id)
                    continue;
                
                if (signal_message_ptr->version != VERSION) {
                    logger.error("version mismatch! local version is " + VERSION +
                        ", other endpoint is " + signal_message_ptr->version + "\n");
                }
                {
                    std::lock_guard lock(signal_mutex);
                    _push_queue(signal_queue, std::move(signal_message_ptr));
                }
                
            }

            else {
                {
                    std::lock_guard lock(telemetry_mutex);
                    _push_queue(_telemetry_queue, malvink_message.get_msgbuf());
                }
               
            }

            std::this_thread::sleep_for(sleep_time);
        }
    }
};
