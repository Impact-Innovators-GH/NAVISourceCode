#ifndef MESSAGE_HANDLER_H
#define MESSAGE_HANDLER_H

#include "protocol.h"

// ─── Callback type ────────────────────────────────────────────────────────────
// Called when a message with a matching type arrives.
// Parameters mirror the Message struct fields for convenience.
typedef void (*MessageCallback)(const Message& msg);

// ─── MessageHandler ───────────────────────────────────────────────────────────
// Maintains a table of (type string → callback) entries.
// Register one or more handlers, then call dispatch() for every parsed message.
//
// Usage:
//   handler.register_handler(MSG_CMD, on_command);
//   handler.register_handler(MSG_ACK, on_ack);
//   ...
//   Message m;
//   if (parse_message(line, &m)) handler.dispatch(m);
//
// Adding a new message type = add one register_handler() call in setup().

class MessageHandler {
public:
    static const uint8_t MAX_HANDLERS = 16;

    MessageHandler();

    /**
     * Register a callback for a given message type string.
     * Multiple callbacks for the same type are all invoked in order.
     * Silently ignores registration if the table is full.
     */
    void register_handler(const char* type, MessageCallback cb);

    /**
     * Invoke all callbacks registered for msg.type.
     * Sends MSG_DBG "UNHANDLED" if no handler is found.
     */
    void dispatch(const Message& msg);

private:
    char            _types[MAX_HANDLERS][8];
    MessageCallback _cbs[MAX_HANDLERS];
    uint8_t         _count;
};

#endif // MESSAGE_HANDLER_H
