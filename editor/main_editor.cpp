#include <QApplication>
#include <QStyleFactory>
#include <QPalette>
#include <cstring>

#include "MainWindow.hpp"

static void applyDarkTheme(QApplication& app) {
    app.setStyle(QStyleFactory::create("Fusion"));
    QPalette pal;
    pal.setColor(QPalette::Window, QColor(30, 34, 42));
    pal.setColor(QPalette::WindowText, QColor(228, 234, 242));
    pal.setColor(QPalette::Base, QColor(22, 25, 31));
    pal.setColor(QPalette::AlternateBase, QColor(36, 40, 49));
    pal.setColor(QPalette::ToolTipBase, QColor(30, 34, 42));
    pal.setColor(QPalette::ToolTipText, QColor(228, 234, 242));
    pal.setColor(QPalette::Text, QColor(228, 234, 242));
    pal.setColor(QPalette::Button, QColor(44, 50, 62));
    pal.setColor(QPalette::ButtonText, QColor(228, 234, 242));
    pal.setColor(QPalette::Highlight, QColor(62, 132, 224));
    pal.setColor(QPalette::HighlightedText, QColor(255, 255, 255));
    app.setPalette(pal);
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    applyDarkTheme(app);

    bool smokeTest = false;
    const char* mapPath = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--smoke-test") == 0) smokeTest = true;
        else if (std::strncmp(argv[i], "--map=", 6) == 0) mapPath = argv[i] + 6;
    }

    rmj_engine_config cfg{};
    cfg.title = "Ramanuj Designer Core";
    cfg.width = 640;
    cfg.height = 400;
    cfg.headless = true; /* Offscreen Vulkan / BVH surface blitted into Qt6 ViewportWidget */
    cfg.backend = RMJ_BACKEND_AUTO;
    cfg.render_mode = RMJ_RENDER_RASTER;
    cfg.pt_max_bounces = 4;
    cfg.map_path = mapPath;

    rmj_engine* eng = rmj_engine_create(&cfg);
    if (!eng) return 1;

    MainWindow win(eng);
    if (smokeTest) {
        rmj_engine_step(eng, 1.0f / 60.0f);
        rmj_engine_set_render_mode(eng, RMJ_RENDER_PATHTRACE);
        rmj_engine_step(eng, 1.0f / 60.0f);
        win.refreshAllPanels();
        u32 fw = 0, fh = 0;
        const u8* rgba = rmj_rhi_get_framebuffer_rgba8(rmj_engine_get_rhi(eng), &fw, &fh);
        int ok = (rgba && fw > 0 && fh > 0) ? 0 : 1;
        rmj_engine_destroy(eng);
        return ok;
    }

    win.show();
    int rc = app.exec();
    rmj_engine_destroy(eng);
    return rc;
}
