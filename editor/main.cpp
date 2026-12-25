#include "MainWindow.hpp"

#include <QApplication>
#include <QMetaObject>
#include <QTimer>

#include <cstdio>
#include <cstring>

extern "C" {
#include "ramanuj/core/alloc.h"
#include "ramanuj/core/log.h"
#include "ramanuj/editor/editor.h"
}

static MainWindow* g_win = nullptr;

static void editor_log_sink(rmj_log_level level, rmj_u64 /*ts*/, const char* cat, const char* msg, void* /*ud*/) {
    if (level == RMJ_LOG_ERROR) {
        std::fprintf(stderr, "[ERROR] [%s] %s\n", cat ? cat : "engine", msg ? msg : "");
    }
    if (!g_win) return;
    const QString line = QString("[%1] %2").arg(QString::fromUtf8(cat ? cat : "engine"),
                                                QString::fromUtf8(msg ? msg : ""));
    QMetaObject::invokeMethod(g_win, [line]() {
        if (g_win) g_win->appendLogLine(line);
    }, Qt::QueuedConnection);
}

int main(int argc, char** argv) {
    bool smoke = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--smoke-test") == 0) smoke = true;
    }

    QApplication app(argc, argv);
    if (!rmj_result_is_ok(rmj_log_init()) || !rmj_result_is_ok(rmj_memory_init())) {
        return 1;
    }
    rmj_editor* ed = nullptr;
    rmj_editor_desc d = {};
    d.struct_size = static_cast<rmj_u32>(sizeof(d));
    if (!rmj_result_is_ok(rmj_editor_create(&d, &ed))) {
        rmj_memory_shutdown();
        rmj_log_shutdown();
        return 1;
    }

    int rc = 0;
    {
        MainWindow win(ed);
        g_win = &win;
        rmj_log_set_sink(editor_log_sink, nullptr);
        win.show();

        int smokeRc = 0;
        if (smoke) {
            rmj_entity_uuid uid = 0ULL;
            if (!rmj_result_is_ok(rmj_editor_cmd_create_entity(ed, "SmokeEntity", 0ULL, &uid))) {
                smokeRc = 2;
            } else {
                win.refreshAll();
                win.renderViewportNow();
                QTimer::singleShot(150, &app, &QApplication::quit);
            }
        }

        rc = (smokeRc == 0) ? app.exec() : smokeRc;
        rmj_log_set_sink(nullptr, nullptr);
        g_win = nullptr;
    }
    rmj_editor_destroy(ed);
    const rmj_u64 leaks = rmj_memory_check_leaks(true);
    rmj_memory_shutdown();
    rmj_log_shutdown();
    return (rc == 0 && leaks == 0ULL) ? 0 : 1;
}
