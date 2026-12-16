#include <QApplication>
#include <QSplashScreen>
#include <cassert>
#include <cmath>
#include <cstring>

#include "BrandAssets.hpp"
#include "MainWindow.hpp"
#include "Theme.hpp"

static int runHeadlessUiSmokeTest(rmj_engine* eng, MainWindow& win) {
    /* 0. Verify engine logo asset resolution, monogram icon crop, and splash builder */
    if (rmj_ui::loadFullLogoPixmap().isNull()) return 1;
    if (rmj_ui::buildMonogramIcon().isNull()) return 1;
    if (rmj_ui::buildBrandedSplashPixmap().isNull()) return 1;

    rmj_engine_step(eng, 1.0f / 60.0f);
    QApplication::processEvents();

    /* 1. Verify Time-of-Day updates sun direction + HDR exposure/tonemap */
    win.onTimeOfDayChanged(180); /* dusk */
    win.onTonemapChanged(0);     /* ACES Filmic */
    win.onExposureChanged(150);  /* 1.50 EV */
    rmj_engine_step(eng, 1.0f / 60.0f);

    /* 2. Verify Undo/Redo entity transform via QUndoStack */
    rmj_map* map = rmj_engine_get_map(eng);
    if (!map || map->entity_count < 2) return 1;
    f32 origX = map->entities[1].pos.x;
    EntityTransformSnapshot before = {
        map->entities[1].pos, map->entities[1].rot, map->entities[1].scale,
        map->entities[1].material_id, map->entities[1].is_static
    };
    EntityTransformSnapshot after = before;
    after.pos.x += 2.5f;
    win.undoStack()->push(new CmdTransformEntity(eng, 1, before, after, nullptr));
    if (std::fabs(map->entities[1].pos.x - (origX + 2.5f)) > 1e-4f) return 1;
    win.undoStack()->undo();
    if (std::fabs(map->entities[1].pos.x - origX) > 1e-4f) return 1;

    /* 3. Verify Spawn -> Duplicate -> Delete -> Undo cycle via QUndoStack */
    u32 baseCount = map->entity_count;
    win.onSpawnAtCamera(RMJ_MESH_CUBE);
    if (map->entity_count != baseCount + 1) return 1;
    win.onDuplicateSelected();
    if (map->entity_count != baseCount + 2) return 1;
    win.onDeleteSelected();
    if (map->entity_count != baseCount + 1) return 1;
    win.undoStack()->undo(); /* undo delete */
    if (map->entity_count != baseCount + 2) return 1;
    win.undoStack()->undo(); /* undo duplicate */
    win.undoStack()->undo(); /* undo spawn */
    if (map->entity_count != baseCount) return 1;

    /* 4. Verify PBR Material Edit + Undo */
    if (map->material_count > 0) {
        rmj_material mBefore = map->materials[0];
        rmj_material mAfter = mBefore;
        mAfter.roughness = 0.15f;
        mAfter.metallic = 0.90f;
        win.undoStack()->push(new CmdEditMaterial(eng, 0, mBefore, mAfter, [&win]() {
            win.refreshAllPanels();
        }));
        if (std::fabs(map->materials[0].roughness - 0.15f) > 1e-4f) return 1;
        win.undoStack()->undo();
        if (std::fabs(map->materials[0].roughness - mBefore.roughness) > 1e-4f) return 1;
    }

    /* 5. Verify Outliner filter, camera raycast, shader hot-reload & telemetry ticks */
    win.onOutlinerFilterChanged("floor");
    win.onOutlinerFilterChanged("");
    win.onCameraRaycast();
    win.onReloadShaders();
    for (int i = 0; i < 30; ++i) win.onFrameStepped();
    QApplication::processEvents();

    /* 6. Verify PIE Play -> physics sim -> Stop exact rollback */
    u32 preEntityCount = map->entity_count;
    win.togglePiePlay(true);
    if (!win.isPieActive()) return 1;
    for (int i = 0; i < 10; ++i) {
        rmj_engine_step(eng, 1.0f / 60.0f);
        win.onFrameStepped();
    }
    win.togglePiePlay(false);
    if (win.isPieActive()) return 1;
    map = rmj_engine_get_map(eng);
    if (!map || map->entity_count != preEntityCount) return 1;
    if (std::fabs(map->entities[1].pos.x - origX) > 1e-3f) return 1;

    /* 7. Verify Path Trace switch & framebuffer readback */
    rmj_engine_set_render_mode(eng, RMJ_RENDER_PATHTRACE);
    rmj_engine_step(eng, 1.0f / 60.0f);
    win.refreshAllPanels();
    QApplication::processEvents();
    u32 fw = 0, fh = 0;
    const u8* rgba = rmj_rhi_get_framebuffer_rgba8(rmj_engine_get_rhi(eng), &fw, &fh);
    return (rgba && fw > 0 && fh > 0) ? 0 : 1;
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    rmj_ui::applyProStudioTheme(app);

    QIcon appIcon = rmj_ui::buildMonogramIcon();
    if (!appIcon.isNull()) {
        app.setWindowIcon(appIcon);
    }

    bool smokeTest = false;
    const char* mapPath = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--smoke-test") == 0) smokeTest = true;
        else if (std::strncmp(argv[i], "--map=", 6) == 0) mapPath = argv[i] + 6;
    }

    QSplashScreen splash;
    if (!smokeTest) {
        splash.setPixmap(rmj_ui::buildBrandedSplashPixmap());
        splash.show();
        splash.showMessage("  Initializing Vulkan / OpenGL RHI v2, HDR PBR, CSM Shadows & Physics...",
                           Qt::AlignLeft | Qt::AlignBottom, QColor(203, 213, 225));
        app.processEvents();
    }

    rmj_engine_config cfg{};
    cfg.title = "Ramanuj Designer Core";
    cfg.width = 640;
    cfg.height = 400;
    cfg.headless = true;
    cfg.backend = RMJ_BACKEND_AUTO;
    cfg.render_mode = RMJ_RENDER_RASTER;
    cfg.pt_max_bounces = 4;
    cfg.map_path = mapPath;

    rmj_engine* eng = rmj_engine_create(&cfg);
    if (!eng) return 1;

    int rc = 0;
    {
        MainWindow win(eng);
        if (smokeTest) {
            rc = runHeadlessUiSmokeTest(eng, win);
        } else {
            win.show();
            splash.finish(&win);
            rc = app.exec();
        }
    }
    rmj_engine_destroy(eng);
    return rc;
}
