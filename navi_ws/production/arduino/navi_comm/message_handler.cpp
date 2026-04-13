#include "message_handler.h"
#include <string.h>
#include <stdio.h>

MessageHandler::MessageHandler() : _count(0) {
    memset(_types, 0, sizeof(_types));
    memset(_cbs,   0, sizeof(_cbs));
}

void MessageHandler::register_handler(const char* type, MessageCallback cb) {
    if (_count >= MAX_HANDLERS) return;
    strncpy(_types[_count], type, sizeof(_types[_count]) - 1);
    _types[_count][sizeof(_types[_count]) - 1] = '\0';
    _cbs[_count] = cb;
    _count++;
}

void MessageHandler::dispatch(const Message& msg) {
    bool found = false;
    for (uint8_t i = 0; i < _count; i++) {
        if (strcmp(_types[i], msg.type) == 0) {
            _cbs[i](msg);
            found = true;
        }
    }
    if (!found) {
        // Send a debug message so the Pi knows we received something unrecognised
        char dbg[64];
        snprintf(dbg, sizeof(dbg), "UNHANDLED_TYPE:%s", msg.type);
        send_message(MSG_DBG, msg.seq, "", dbg);
    }
}
