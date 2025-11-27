#include "logger_config.h"
#include <Preferences.h>

static Preferences prefs;
static const char* NS_NAME = "logger";

bool loadLoggerConfig(LoggerConfig& cfg) {
    if (!prefs.begin(NS_NAME, true)) { // read-only
        return false;
    }

    uint8_t version = prefs.getUChar("ver", 0);
    if (version != 1) {
        prefs.end();
        return false;
    }

    String site = prefs.getString("site", "");
    uint32_t interval = prefs.getULong("interval", 0);

    prefs.end();

    if (interval < 5 || interval > 3600) {
        return false;
    }

    LoggerConfig loaded = defaultLoggerConfig();
    if (site.length() > 0) {
        site.toCharArray(loaded.siteName, sizeof(loaded.siteName));
        loaded.siteName[sizeof(loaded.siteName) - 1] = '\0';
    }
    loaded.logIntervalSec = interval;

    cfg = loaded;
    return true;
}

bool saveLoggerConfig(const LoggerConfig& cfg) {
    if (!prefs.begin(NS_NAME, false)) { // read-write
        return false;
    }

    prefs.putUChar("ver", 1);
    prefs.putString("site", String(cfg.siteName));
    prefs.putULong("interval", cfg.logIntervalSec);

    prefs.end();
    return true;
}
