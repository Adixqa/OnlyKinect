#include "OkLog.h"

#include <mutex>
#include <sstream>
#include <streambuf>
#include <string>

namespace {
    std::mutex sinkMutex;
    ok::LogSink sink = nullptr;
    void* sinkUser = nullptr;

    class LineBuffer : public std::streambuf {
    protected:
        int overflow(int c) override {
            if (c == EOF) return EOF;
            std::lock_guard<std::mutex> lock(bufferMutex);
            if (c == '\n') {
                Flush();
            } else {
                line.push_back(static_cast<char>(c));
            }
            return c;
        }

    private:
        void Flush() {
            std::lock_guard<std::mutex> lock(sinkMutex);
            if (sink != nullptr && !line.empty()) {
                const bool problem = line.find("ail") != std::string::npos || line.find("rror") != std::string::npos || line.find("arning") != std::string::npos;
                sink(problem ? 1 : 0, line.c_str(), sinkUser);
            }
            line.clear();
        }

        std::mutex bufferMutex;
        std::string line;
    };

    LineBuffer& Buffer() {
        static LineBuffer buffer;
        return buffer;
    }
}

namespace ok {
    void SetLogSink(LogSink newSink, void* user) {
        std::lock_guard<std::mutex> lock(sinkMutex);
        sink = newSink;
        sinkUser = user;
    }

    std::ostream& Log() {
        static std::ostream stream(&Buffer());
        return stream;
    }
}
