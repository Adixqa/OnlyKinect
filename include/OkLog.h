#ifndef ONLYKINECT_OKLOG_H
#define ONLYKINECT_OKLOG_H

#include <ostream>

namespace ok {
    typedef void (*LogSink)(int level, const char* message, void* user);

    void SetLogSink(LogSink sink, void* user);

    std::ostream& Log();
}

#define OK_LOG (::ok::Log())

#endif
