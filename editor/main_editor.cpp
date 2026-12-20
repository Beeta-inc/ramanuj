#include <QApplication>
#include <QSplashScreen>
#include <cassert>
#include <cmath>
#include <cstring>

#include "BrandAssets.hpp"
#include "CodePanel.hpp"
#include "CommandPalette.hpp"
#include "ImportAssetDialog.hpp"
#include "MainWindow.hpp"
#include "MaterialGraphPanel.hpp"
#include "MeshMakerPanel.hpp"
#include "CharacterRigPanel.hpp"
#include "SimulationPanel.hpp"
#include "StudioIcons.hpp"
#include "Theme.hpp"
#include "TourOverlay.hpp"
#include "ParticleFxPanel.hpp"
#include "ZeroProjectDialog.hpp"
#include "ramanuj/render/mesh.h"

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

    /* 2. Verify ID-stable Undo/Redo entity transform + physics inv_mass sync */
    rmj_map* map = rmj_engine_get_map(eng);
    if (!map || map->entity_count < 2) return 1;
    u32 targetId = map->entities[1].id;
    f32 origX = map->entities[1].pos.x;
    EntityTransformSnapshot before = snapshotFromEntity(map->entities[1]);
    EntityTransformSnapshot after = before;
    after.pos.x += 2.5f;
    after.is_static = !before.is_static;
    win.undoStack()->push(new CmdTransformEntity(eng, targetId, before, after, [&win]() {
        win.refreshAllPanels();
    }));
    int idxAfter = findEntityIndexById(map, targetId);
    if (idxAfter < 0 || std::fabs(map->entities[idxAfter].pos.x - (origX + 2.5f)) > 1e-4f) return 1;
    /* Check physics body inverse mass updated dynamically with Static/Dynamic switch */
    rmj_rigid_body* rb = rmj_physics_get_body(rmj_engine_get_physics(eng), map->entities[idxAfter].physics_body_id);
    if (rb && after.is_static && rb->inv_mass != 0.0f) return 1;
    if (rb && !after.is_static && rb->inv_mass <= 0.0f) return 1;
    win.undoStack()->undo();
    idxAfter = findEntityIndexById(map, targetId);
    if (idxAfter < 0 || std::fabs(map->entities[idxAfter].pos.x - origX) > 1e-4f) return 1;

    /* 3. Verify Place Actors -> Duplicate -> Delete -> Undo cycle (including Light & NPC) */
    u32 baseCount = map->entity_count;
    win.onPlacePresetActor("cube");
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

    u32 baseLights = map->light_count;
    win.onPlacePresetActor("light_warm");
    if (map->light_count != baseLights + 1) return 1;
    win.onDeleteSelected();
    if (map->light_count != baseLights) return 1;

    /* 4. Verify PBR Material Edit + Preset + Undo */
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

    /* 4B. Verify Custom .obj Import, 50% Spatial LOD Generation & Biped Placement */
    {
        const char* smokeObj = "/tmp/rmj_editor_smoke.obj";
        FILE* f = std::fopen(smokeObj, "wb");
        if (!f) return 1;
        std::fprintf(f,
            "v -1 0 -1\nv 1 0 -1\nv 1 0 1\nv -1 0 1\nv 0 2 0\n"
            "f 1 2 5\nf 2 3 5\nf 3 4 5\nf 4 1 5\nf 1 3 2\nf 1 4 3\n");
        std::fclose(f);
        u32 cmId = win.importMeshFile(smokeObj, true);
        std::remove(smokeObj);
        if (cmId == 0U || map->custom_mesh_count < 1U) return 1;
        win.onGenerateSelectedLod();
        if (map->custom_mesh_count < 2U) return 1;
        if (!win.entityMeshCombo() || win.entityMeshCombo()->count() < 6) return 1;
        if (!win.componentTree() || win.componentTree()->topLevelItemCount() < 1) return 1;
        win.onApplyPbrTexturePreset();
        win.onPlacePresetActor("biped");
    }

    /* 5. Verify Viewport Gizmo modes (Rotate / Scale / Local / Wireframe), Content Drawer toggle & raycast */
    win.viewport()->setGizmoMode(ViewportWidget::GizmoMode::Rotate);
    win.viewport()->setGizmoSpace(ViewportWidget::GizmoSpace::Local);
    win.viewport()->setShowBounds(true);
    win.viewport()->setShadingMode(ViewportWidget::ShadingMode::Wireframe);
    win.viewport()->repaint();
    win.onOutlinerFilterChanged("pillar");
    win.onOutlinerFilterChanged("");
    win.onToggleContentDrawer();
    win.onToggleContentDrawer();
    win.onCameraRaycast();
    win.onReloadShaders();
    for (int i = 0; i < 15; ++i) win.onFrameStepped();
    QApplication::processEvents();
    win.viewport()->setGizmoSpace(ViewportWidget::GizmoSpace::World);
    win.viewport()->setShowBounds(false);
    win.viewport()->setShadingMode(ViewportWidget::ShadingMode::Lit);

    /* 6. Verify PIE Play -> physics sim -> Stop exact rollback */
    u32 preEntityCount = map->entity_count;
    win.togglePiePlay(true);
    if (!win.isPieActive()) { std::fprintf(stderr, "[smoke] fail: pie start\n"); return 1; }
    for (int i = 0; i < 10; ++i) {
        rmj_engine_step(eng, 1.0f / 60.0f);
        win.onFrameStepped();
    }
    win.togglePiePlay(false);
    if (win.isPieActive()) { std::fprintf(stderr, "[smoke] fail: pie stop\n"); return 1; }
    map = rmj_engine_get_map(eng);
    if (!map || map->entity_count != preEntityCount) { std::fprintf(stderr, "[smoke] fail: pie rollback\n"); return 1; }

    /* 7. Verify Clear Scene removes ALL Entities, Lights, NPCs & Terrain (no permanent objects!) */
    win.onClearScene();
    if (map->entity_count != 0 || map->light_count != 0 || map->terrain_vert_count != 0) {
        std::fprintf(stderr, "[smoke] fail: clear scene (%u/%u/%u)\n", map->entity_count, map->light_count, map->terrain_vert_count);
        return 1;
    }
    if (rmj_npc_count(rmj_engine_get_npcs(eng)) != 0) { std::fprintf(stderr, "[smoke] fail: clear npcs\n"); return 1; }

    /* Step Raster -> Switch to Path Trace after scene clear (tests BVH/AS invalidation!) */
    rmj_engine_step(eng, 1.0f / 60.0f);
    rmj_engine_set_render_mode(eng, RMJ_RENDER_PATHTRACE);
    rmj_engine_step(eng, 1.0f / 60.0f);
    rmj_engine_set_render_mode(eng, RMJ_RENDER_RASTER);

    /* 8. Verify New Empty Void Map leaves clean 0-entity canvas */
    win.onNewEmptyVoidMap();
    map = rmj_engine_get_map(eng);
    if (!map || map->entity_count != 0 || map->light_count != 1) {
        std::fprintf(stderr, "[smoke] fail: empty void map (%u/%u)\n", map ? map->entity_count : 99, map ? map->light_count : 99);
        return 1;
    }
    win.refreshAllPanels();
    QApplication::processEvents();

    /* 9. Verify Blender-grade AssetImportDialog, ZeroProjectDialog & TourOverlay */
    {
        const char* impObj = "/tmp/rmj_import_test.obj";
        FILE* f = std::fopen(impObj, "wb");
        if (!f) return 1;
        std::fprintf(f,
            "v -1 -1 0\nv 1 -1 0\nv 1 1 0\nv -1 1 0\nv 0 0 2\n"
            "f 1 2 5\nf 2 3 5\nf 3 4 5\nf 4 1 5\nf 1 3 2\nf 1 4 3\n");
        std::fclose(f);
        rmj_ui::AssetImportDialog dlg(QString::fromUtf8(impObj), &win);
        std::remove(impObj);
        if (!dlg.hasValidMesh()) { std::fprintf(stderr, "[smoke] fail: import dlg\n"); return 1; }
        rmj_ui::MeshImportOptions opts = dlg.options();
        opts.convertZUpToYUp = false;
        opts.unitScale = 1.0;
        opts.pivotMode = 2; /* Ground Y=0 */
        rmj_mesh_asset outMesh{};
        rmj_ui::applyMeshTransformPipeline(dlg.rawMesh(), opts, &outMesh);
        if (outMesh.vertex_count == 0U || std::fabs(outMesh.bounds.min.y) > 1e-3f) {
            std::fprintf(stderr, "[smoke] fail: ground align\n");
            rmj_mesh_asset_free(&outMesh);
            return 1;
        }
        rmj_mesh_asset_free(&outMesh);

        rmj_ui::ZeroProjectDialog hub(&win);
        Q_UNUSED(hub);
        win.onStartTour();

        rmj_ui::CommandPaletteDialog pal(&win);
        pal.setCommands({
            {"Project", "Blank Zero", "", "", QIcon(), nullptr},
            {"Asset", "Import 3D Mesh", "", "Ctrl+I", QIcon(), nullptr}
        });
        if (pal.visibleCommandCount() != 2) { std::fprintf(stderr, "[smoke] fail: palette\n"); return 1; }
        QApplication::processEvents();
    }

    /* 10. Verify UE5 Major Document Tabs (7 tabs), Bottom Drawer (3 tabs), Material Graph, Sun persistence & End Floor Snap */
    {
        if (!win.bottomTabs() || win.bottomTabs()->count() < 3) {
            std::fprintf(stderr, "[smoke] fail: bottomTabs=%d\n", win.bottomTabs() ? win.bottomTabs()->count() : -1);
            return 1;
        }
        if (!win.workspaceTabs() || win.workspaceTabs()->count() < 7) {
            std::fprintf(stderr, "[smoke] fail: workspaceTabs=%d\n", win.workspaceTabs() ? win.workspaceTabs()->count() : -1);
            return 1;
        }
        if (!win.meshMakerPanel() || !win.materialGraphPanel() || !win.characterRigPanel() ||
            !win.vfxPanel() || !win.codePanel() || !win.simulationPanel()) {
            std::fprintf(stderr, "[smoke] fail: null panel\n");
            return 1;
        }

        win.onTimeOfDayChanged(120);
        win.onSunIntensityChanged(55);
        if (!map || std::fabs(map->sun_intensity - 5.5f) > 1e-2f) {
            std::fprintf(stderr, "[smoke] fail: sun_intensity=%f\n", map ? map->sun_intensity : -1.0f);
            return 1;
        }

        win.onPlacePresetActor("cube");
        win.onSnapSelectedToFloor();

        rmj_mesh_asset arch{}, mh{};
        if (!rmj_mesh_build_arch(3.2f, 3.6f, 0.8f, 12, &arch) || arch.vertex_count == 0 || arch.index_count == 0) {
            std::fprintf(stderr, "[smoke] fail: arch\n");
            rmj_mesh_asset_free(&arch);
            return 1;
        }
        rmj_mesh_asset_free(&arch);

        rmj_metahuman_dna dna = rmj_metahuman_default_dna();
        dna.shoulder_width = 1.15f;
        dna.groom_style = 2;
        if (!rmj_mesh_build_metahuman(&dna, &mh) || mh.vertex_count < 100 ||
            (mh.vertices[0].weights.x + mh.vertices[0].weights.y + mh.vertices[0].weights.z + mh.vertices[0].weights.w) <= 0.1f) {
            std::fprintf(stderr, "[smoke] fail: metahuman\n");
            rmj_mesh_asset_free(&mh);
            return 1;
        }
        rmj_mesh_asset_free(&mh);

        for (int t = 1; t <= 6; ++t) {
            win.focusWorkspaceTab(t);
            QApplication::processEvents();
        }
        win.focusWorkspaceTab(0);
    }

    /* 11. Verify Open World Generator, Sub-Level Streaming Merge, Vehicle Physics, Sky Atmosphere & CPU Particle FX */
    {
        win.onBuildOpenWorld("alpine_smoke", 48u, 3.0f, 0u);
        map = rmj_engine_get_map(eng);
        if (!map || map->terrain.grid_x != 48u || map->entity_count < 15u) {
            std::fprintf(stderr, "[smoke] fail: openworld build\n");
            return 1;
        }
        if (!win.viewport()->hasActiveVehicle()) {
            std::fprintf(stderr, "[smoke] fail: autoDetectActiveVehicle failed\n");
            return 1;
        }

        /* Additive UE5 Sub-Level Streaming merge test */
        rmj_map* sub = rmj_map_create("outpost_sublevel");
        rmj_mesh_asset twr{};
        if (rmj_mesh_build_tower(3.5f, 12.0f, 3u, &twr)) {
            rmj_material tm{}; tm.albedo = {0.7f, 0.7f, 0.75f}; tm.roughness = 0.4f; tm.ior = 1.5f;
            rmj_map_entity te{};
            std::snprintf(te.name, sizeof(te.name), "StreamedTower");
            te.custom_mesh_id = rmj_map_add_mesh(sub, &twr);
            te.material_id = rmj_map_add_material(sub, &tm);
            te.pos = rmj_v3(0.0f, 0.0f, 0.0f);
            te.rot = rmj_quat_identity();
            te.scale = rmj_v3(1.0f, 1.0f, 1.0f);
            rmj_map_add_entity(sub, &te);
            rmj_mesh_asset_free(&twr);
        }
        u32 beforeSub = map->entity_count;
        u32 merged = rmj_map_merge_sublevel(map, sub, rmj_v3(42.0f, 0.0f, -18.0f), rmj_engine_get_physics(eng));
        rmj_map_destroy(sub);
        if (merged < 1u || map->entity_count != beforeSub + merged) {
            std::fprintf(stderr, "[smoke] fail: sublevel merge (%u)\n", merged);
            return 1;
        }

        /* Chaos 4-wheel suspension drive step test */
        win.onToggleDriveMode(true);
        if (!win.viewport()->isDriveMode()) {
            std::fprintf(stderr, "[smoke] fail: drive mode enable\n");
            return 1;
        }
        rmj_vehicle veh = win.viewport()->activeVehicleState();
        rmj_vehicle_set_input(&veh, 1.0f, 0.25f, false, true);
        auto terrainFn = [](const void* ctx, f32 x, f32 z) -> f32 {
            return rmj_map_sample_terrain_height(static_cast<const rmj_map*>(ctx), x, z);
        };
        for (int s = 0; s < 25; ++s) {
            rmj_vehicle_step(&veh, rmj_engine_get_physics(eng), 0.016f, terrainFn, map);
            rmj_engine_step_sim_only(eng, 0.016f);
        }
        if (std::fabs(veh.speed_mps) <= 0.1f) {
            std::fprintf(stderr, "[smoke] fail: vehicle acceleration (%f)\n", veh.speed_mps);
            return 1;
        }
        win.onToggleDriveMode(false);

        /* Physical atmosphere + sunset + CPU multi-style Particle FX */
        win.onTimeOfDayChanged(175);
        rmj_vec3 skySunset = rmj_rhi_eval_atmosphere(
            rmj_v3_norm(rmj_v3(0.4f, 0.12f, 0.2f)),
            rmj_v3_norm(rmj_v3(0.85f, 0.12f, 0.4f)),
            rmj_v3(1.0f, 0.65f, 0.38f),
            3.2f, 0.012f, 0.45f, 1.0f
        );
        if (!(skySunset.x > 0.0f && skySunset.x < 50.0f)) {
            std::fprintf(stderr, "[smoke] fail: eval_atmosphere\n");
            return 1;
        }
        if (win.vfxPanel() && win.vfxPanel()->manager()) {
            win.vfxPanel()->manager()->addPresetEmitter("lightning", rmj_v3(0.0f, 3.0f, 0.0f));
            win.vfxPanel()->manager()->addPresetEmitter("explosion", rmj_v3(3.0f, 1.5f, 0.0f));
            for (int s = 0; s < 8; ++s) win.vfxPanel()->manager()->step(0.025f);
            if (!win.vfxPanel()->manager()->hasActiveParticles()) {
                std::fprintf(stderr, "[smoke] fail: vfx particles\n");
                return 1;
            }
            win.vfxPanel()->manager()->clear();
        }
    }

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
    const char* dumpUiPath = nullptr;
    const char* dumpImportPath = nullptr;
    const char* dumpHubPath = nullptr;
    const char* dumpTourPath = nullptr;
    const char* dumpEmptyPath = nullptr;
    const char* dumpCmdPath = nullptr;
    const char* dumpOpenWorldPath = nullptr;
    const char* dumpTabsDir = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--smoke-test") == 0) smokeTest = true;
        else if (std::strncmp(argv[i], "--map=", 6) == 0) mapPath = argv[i] + 6;
        else if (std::strncmp(argv[i], "--dump-ui=", 10) == 0) dumpUiPath = argv[i] + 10;
        else if (std::strncmp(argv[i], "--dump-import=", 14) == 0) dumpImportPath = argv[i] + 14;
        else if (std::strncmp(argv[i], "--dump-hub=", 11) == 0) dumpHubPath = argv[i] + 11;
        else if (std::strncmp(argv[i], "--dump-tour=", 12) == 0) dumpTourPath = argv[i] + 12;
        else if (std::strncmp(argv[i], "--dump-empty=", 13) == 0) dumpEmptyPath = argv[i] + 13;
        else if (std::strncmp(argv[i], "--dump-cmd=", 11) == 0) dumpCmdPath = argv[i] + 11;
        else if (std::strncmp(argv[i], "--dump-openworld=", 17) == 0) dumpOpenWorldPath = argv[i] + 17;
        else if (std::strncmp(argv[i], "--dump-tabs=", 12) == 0) dumpTabsDir = argv[i] + 12;
    }

    const bool anyDump = dumpUiPath || dumpImportPath || dumpHubPath || dumpTourPath || dumpEmptyPath || dumpCmdPath || dumpOpenWorldPath || dumpTabsDir;
    QSplashScreen splash;
    if (!smokeTest && !anyDump) {
        splash.setPixmap(rmj_ui::buildBrandedSplashPixmap());
        splash.show();
        splash.showMessage("  Initializing Vulkan / OpenGL RHI v2, HDR PBR, CSM Shadows & Physics...",
                           Qt::AlignLeft | Qt::AlignBottom, QColor(203, 213, 225));
        app.processEvents();
    }

    rmj_engine_config cfg{};
    cfg.title = "Ramanuj Studio Core";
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
        } else if (anyDump) {
            win.resize(1640, 960);
            win.show();
            for (int i = 0; i < 6; ++i) {
                app.processEvents();
                win.viewport()->repaint();
            }
            win.viewport()->requestRedraw(2);
            QTimer::singleShot(150, &app, [&]() {
                app.processEvents();
                bool ok = true;
                if (dumpUiPath) {
                    win.repaint();
                    ok = ok && win.grab().save(QString::fromUtf8(dumpUiPath));
                }
                if (dumpTourPath) {
                    win.onStartTour();
                    app.processEvents();
                    win.repaint();
                    ok = ok && win.grab().save(QString::fromUtf8(dumpTourPath));
                }
                if (dumpHubPath) {
                    rmj_ui::ZeroProjectDialog hub(&win);
                    hub.show();
                    app.processEvents();
                    hub.repaint();
                    ok = ok && hub.grab().save(QString::fromUtf8(dumpHubPath));
                }
                if (dumpImportPath) {
                    const char* sampleObj = "/tmp/rmj_sample_preview.obj";
                    FILE* sf = std::fopen(sampleObj, "wb");
                    if (sf) {
                        std::fprintf(sf,
                            "v -1 0 -1\nv 1 0 -1\nv 1 0 1\nv -1 0 1\nv 0 2.2 0\n"
                            "v -0.6 2.2 -0.6\nv 0.6 2.2 -0.6\nv 0.6 2.2 0.6\nv -0.6 2.2 0.6\nv 0 3.2 0\n"
                            "f 1 2 5\nf 2 3 5\nf 3 4 5\nf 4 1 5\nf 1 3 2\nf 1 4 3\n"
                            "f 6 7 10\nf 7 8 10\nf 8 9 10\nf 9 6 10\n");
                        std::fclose(sf);
                    }
                    rmj_ui::AssetImportDialog imp(QString::fromUtf8(sampleObj), &win);
                    imp.show();
                    app.processEvents();
                    imp.repaint();
                    ok = ok && imp.grab().save(QString::fromUtf8(dumpImportPath));
                    std::remove(sampleObj);
                }
                if (dumpEmptyPath) {
                    win.onNewEmptyVoidMap();
                    for (int k = 0; k < 4; ++k) {
                        rmj_engine_step(eng, 0.016f);
                        app.processEvents();
                    }
                    win.viewport()->requestRedraw(2);
                    win.repaint();
                    ok = ok && win.grab().save(QString::fromUtf8(dumpEmptyPath));
                }
                if (dumpCmdPath) {
                    rmj_ui::CommandPaletteDialog pal(&win);
                    pal.setCommands({
                        {"Project", "Open Project & Template Hub", "Zero Project / Look-Dev / Showcase", "Ctrl+N",
                         rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Level, QColor(147, 197, 253)), nullptr},
                        {"Asset", "Import 3D Mesh (.obj / .glb / .gltf)", "Blender/glTF pipeline + LODs + Collider", "Ctrl+I",
                         rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Import, QColor(147, 197, 253)), nullptr},
                        {"Viewport", "Shading: Path Trace GI", "Monte Carlo progressive Global Illumination", "",
                         rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Shaders, QColor(192, 132, 252)), nullptr},
                        {"PIE", "Start Play-In-Editor (PIE)", "Physics & AI simulation with rollback", "",
                         rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Play, QColor(74, 222, 128)), nullptr},
                        {"Select Actor", "pillar_red", "Focus & inspect entity", "",
                         rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D, QColor(147, 197, 253)), nullptr}
                    });
                    pal.show();
                    app.processEvents();
                    pal.repaint();
                    ok = ok && pal.grab().save(QString::fromUtf8(dumpCmdPath));
                }
                if (dumpTabsDir) {
                    QString dir = QString::fromUtf8(dumpTabsDir);
                    struct TabDump { int idx; const char* fname; };
                    static const TabDump kTabDumps[6] = {
                        {1, "tab_meshmaker.png"},
                        {2, "tab_matgraph.png"},
                        {3, "tab_metahuman.png"},
                        {4, "tab_vfx.png"},
                        {5, "tab_code.png"},
                        {6, "tab_sim.png"}
                    };
                    for (const auto& td : kTabDumps) {
                        win.focusWorkspaceTab(td.idx);
                        if (td.idx == 4 && win.vfxPanel() && win.vfxPanel()->manager()) {
                            win.vfxPanel()->manager()->addPresetEmitter("fire", rmj_v3(0.0f, 2.2f, 0.0f));
                            win.vfxPanel()->manager()->addPresetEmitter("portal", rmj_v3(2.8f, 1.8f, -1.0f));
                            for (int s = 0; s < 12; ++s) win.vfxPanel()->manager()->step(0.03f);
                            win.vfxPanel()->refreshList();
                        }
                        app.processEvents();
                        win.repaint();
                        ok = ok && win.grab().save(QString("%1/%2").arg(dir, td.fname));
                    }
                }
                if (dumpOpenWorldPath) {
                    win.onBuildOpenWorld("alpine_valley", 80u, 3.2f, 0u);
                    win.onTimeOfDayChanged(172); /* golden afternoon sun */
                    if (win.vfxPanel() && win.vfxPanel()->manager()) {
                        win.vfxPanel()->manager()->addPresetEmitter("lightning", rmj_v3(6.5f, 3.2f, -4.0f));
                        win.vfxPanel()->manager()->addPresetEmitter("fire", rmj_v3(-5.0f, 1.2f, 2.0f));
                        for (int s = 0; s < 14; ++s) win.vfxPanel()->manager()->step(0.028f);
                    }
                    win.onToggleDriveMode(true);
                    rmj_engine_step_sim_only(eng, 0.016f);
                    app.processEvents();
                    win.viewport()->requestRedraw(2);
                    win.repaint();
                    win.repaint();
                    ok = ok && win.grab().save(QString::fromUtf8(dumpOpenWorldPath));
                }
                app.exit(ok ? 0 : 1);
            });
            rc = app.exec();
        } else {
            win.show();
            splash.finish(&win);
            rc = app.exec();
        }
    }
    rmj_engine_destroy(eng);
    return rc;
}
