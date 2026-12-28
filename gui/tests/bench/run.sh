#!/bin/bash
#runs a command offscreen with every settings, cache, data and home folder
#in a scratch folder (never the user's): BENCH_RUN, else
#/tmp/jgnss_maptrack_run. With Qt from /tmp/qt6root where that's
#there, else the system's
R=${BENCH_RUN:-/tmp/jgnss_maptrack_run}
mkdir -p "$R/config" "$R/cache" "$R/data" "$R/home"
if [ -d /tmp/qt6root/usr/lib/x86_64-linux-gnu ]; then
    export LD_LIBRARY_PATH=/tmp/qt6root/usr/lib/x86_64-linux-gnu
    export QT_PLUGIN_PATH=/tmp/qt6root/usr/lib/x86_64-linux-gnu/qt6/plugins
fi
export QT_QPA_PLATFORM=offscreen
export XDG_CONFIG_HOME="$R/config"
export XDG_CACHE_HOME="$R/cache"
export XDG_DATA_HOME="$R/data"
export HOME="$R/home"
exec "$@"
