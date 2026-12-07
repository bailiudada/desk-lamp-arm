#include "EventReporter.h"

#include <stdarg.h>
#include <stdio.h>

namespace learm {

void EventReporter::write(const char* name, const char* args) {
    if (!out_ || !name || !*name) return;
    ++count_;
    if (args && *args) {
        out_->printf("EVT %s %s\n", name, args);
    } else {
        out_->printf("EVT %s\n", name);
    }
}

void EventReporter::emit(const char* name) { write(name, nullptr); }

void EventReporter::emitf(const char* name, const char* fmt, ...) {
    char buf[120];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    write(name, buf);
}

}  // namespace learm
