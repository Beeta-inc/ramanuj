#include "MainWindow.hpp"

#include <QAction>
#include <QApplication>
#include <QDockWidget>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QMenuBar>
#include <QMessageBox>
#include <QStatusBar>
#include <QTabWidget>
#include <QToolBar>
#include <QVBoxLayout>
#include <cmath>
#include <cstdio>

static const char* factionName(rmj_npc_faction f) {
    switch (f) {
        case RMJ_FACTION_GUARD:    return "Guard";
        case RMJ_FACTION_RAIDER:   return "Raider";
        case RMJ_FACTION_CIVILIAN: return "Civilian";
        case RMJ_FACTION_PLAYER:   return "Player";
        default:                   return "Neutral";
    }
}

static const char* lodName(rmj_npc_lod lod) {
    switch (lod) {
        case RMJ_NPC_LOD0_FULL:    return "LOD0 Full";
        case RMJ_NPC_LOD1_REDUCED: return "LOD1 Red";
        default:                   return "LOD2 Macro";
    }
}

static const char* goalName(rmj_npc_goal g) {
    switch (g) {
        case RMJ_GOAL_PATROL:      return "PATROL";
        case RMJ_GOAL_WORK:        return "WORK";
        case RMJ_GOAL_REST:        return "REST";
        case RMJ_GOAL_INVESTIGATE: return "INVESTIGATE";
        case RMJ_GOAL_ENGAGE:      return "ENGAGE";
        case RMJ_GOAL_FLEE:        return "FLEE";
        default:                   return "IDLE";
    }
}

MainWindow::MainWindow(rmj_engine* engine, QWidget* parent)
    : QMainWindow(parent), m_engine(engine) {
    setWindowTitle("Ramanuj Engine Designer — Vulkan / RT / Physics / Multi-Layer NPC");
    resize(1520, 920);

    m_viewport = new ViewportWidget(m_engine, this);
    setCentralWidget(m_viewport);
    connect(m_viewport, &ViewportWidget::frameStepped, this, &MainWindow::onFrameStepped);

    setupMenusAndToolbar();
    setupMapBuilderDock();
    setupNpcDock();
    setupPhysicsDock();
    setupConsoleDock();

    refreshAllPanels();
    logMessage("Ramanuj Qt6 Designer initialized (C11 core + GNU Make).");
    statusBar()->showMessage("Ready — Use WASD + Q/E + Right-Mouse-Drag in viewport to fly camera. Keys 1/2/3 switch Raster/RT/PT.");
}

void MainWindow::setupMenusAndToolbar() {
    QMenu* fileMenu = menuBar()->addMenu("&File");
    fileMenu->addAction("New Empty Map", this, &MainWindow::onNewMap);
    fileMenu->addAction("Open .rmjmap...", this, &MainWindow::onOpenMap);
    fileMenu->addAction("Save .rmjmap...", this, &MainWindow::onSaveMap);
    fileMenu->addSeparator();
    fileMenu->addAction("Export Render (PPM)...", this, &MainWindow::onExportPpm);
    fileMenu->addSeparator();
    fileMenu->addAction("Reset Demo Arena", this, &MainWindow::onResetDemo);
    fileMenu->addAction("Exit", this, &QWidget::close);

    QToolBar* tb = addToolBar("Engine Controls");
    tb->setMovable(false);

    tb->addWidget(new QLabel(" Render Mode: "));
    m_modeCombo = new QComboBox(tb);
    m_modeCombo->addItem("Raster (Vulkan)");
    m_modeCombo->addItem("Raytrace (BVH / RT)");
    m_modeCombo->addItem("Path Trace (Monte Carlo GI)");
    connect(m_modeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onRenderModeChanged);
    tb->addWidget(m_modeCombo);

    tb->addSeparator();
    tb->addWidget(new QLabel(" Viewport Scale: "));
    m_scaleCombo = new QComboBox(tb);
    m_scaleCombo->addItem("100% Native", 1.0f);
    m_scaleCombo->addItem("75% Balanced", 0.75f);
    m_scaleCombo->addItem("50% Fast PT", 0.50f);
    m_scaleCombo->addItem("35% Ultra-Fast PT", 0.35f);
    m_scaleCombo->setCurrentIndex(1);
    connect(m_scaleCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onResScaleChanged);
    tb->addWidget(m_scaleCombo);

    tb->addSeparator();
    m_playPauseBtn = new QPushButton("Pause Sim", tb);
    m_playPauseBtn->setCheckable(true);
    connect(m_playPauseBtn, &QPushButton::toggled, this, &MainWindow::onPlayPauseToggled);
    tb->addWidget(m_playPauseBtn);

    QPushButton* stepBtn = new QPushButton("Step Frame", tb);
    connect(stepBtn, &QPushButton::clicked, this, &MainWindow::onStepFrame);
    tb->addWidget(stepBtn);

    tb->addSeparator();
    QPushButton* dropBtn = new QPushButton("+ Drop Crate", tb);
    connect(dropBtn, &QPushButton::clicked, this, &MainWindow::onDropCrate);
    tb->addWidget(dropBtn);

    QPushButton* alertBtn = new QPushButton("Sound Alert!", tb);
    connect(alertBtn, &QPushButton::clicked, this, &MainWindow::onBroadcastSound);
    tb->addWidget(alertBtn);
}

void MainWindow::setupMapBuilderDock() {
    auto* dock = new QDockWidget("Map Builder & Scene Outliner", this);
    dock->setMinimumWidth(330);
    auto* root = new QWidget(dock);
    auto* vbox = new QVBoxLayout(root);

    /* World Time-of-Day */
    auto* todRow = new QHBoxLayout();
    m_todLabel = new QLabel("Time: 14:00", root);
    m_todSlider = new QSlider(Qt::Horizontal, root);
    m_todSlider->setRange(0, 240);
    m_todSlider->setValue(140);
    connect(m_todSlider, &QSlider::valueChanged, this, &MainWindow::onTimeOfDayChanged);
    todRow->addWidget(m_todLabel);
    todRow->addWidget(m_todSlider);
    vbox->addLayout(todRow);

    /* Outliner */
    vbox->addWidget(new QLabel("Map Entities:"));
    m_entityList = new QListWidget(root);
    m_entityList->setMaximumHeight(160);
    connect(m_entityList, &QListWidget::currentRowChanged, this, &MainWindow::onEntitySelected);
    vbox->addWidget(m_entityList);

    /* Selected Entity Inspector */
    auto* inspBox = new QGroupBox("Selected Entity Inspector", root);
    auto* inspForm = new QFormLayout(inspBox);

    auto makeSpin = [inspBox](double lo, double hi, double step) {
        auto* s = new QDoubleSpinBox(inspBox);
        s->setRange(lo, hi);
        s->setSingleStep(step);
        s->setDecimals(2);
        return s;
    };

    m_selPosX = makeSpin(-200, 200, 0.25);
    m_selPosY = makeSpin(-50, 200, 0.25);
    m_selPosZ = makeSpin(-200, 200, 0.25);
    auto* posRow = new QHBoxLayout();
    posRow->addWidget(m_selPosX);
    posRow->addWidget(m_selPosY);
    posRow->addWidget(m_selPosZ);
    inspForm->addRow("Position:", posRow);

    m_selScaleX = makeSpin(0.1, 100, 0.25);
    m_selScaleY = makeSpin(0.1, 100, 0.25);
    m_selScaleZ = makeSpin(0.1, 100, 0.25);
    auto* scRow = new QHBoxLayout();
    scRow->addWidget(m_selScaleX);
    scRow->addWidget(m_selScaleY);
    scRow->addWidget(m_selScaleZ);
    inspForm->addRow("Scale:", scRow);

    m_selMatCombo = new QComboBox(inspBox);
    inspForm->addRow("Material:", m_selMatCombo);

    auto* applyBtn = new QPushButton("Apply Transform / Material", inspBox);
    connect(applyBtn, &QPushButton::clicked, this, &MainWindow::onApplyEntityTransform);
    inspForm->addRow(applyBtn);
    vbox->addWidget(inspBox);

    /* Map Spawner Tabs */
    auto* spawnTabs = new QTabWidget(root);

    /* Tab 1: Spawn Entity */
    auto* entTab = new QWidget(spawnTabs);
    auto* ef = new QFormLayout(entTab);
    m_spawnMeshCombo = new QComboBox(entTab);
    m_spawnMeshCombo->addItem("Cube", RMJ_MESH_CUBE);
    m_spawnMeshCombo->addItem("Sphere", RMJ_MESH_SPHERE);
    m_spawnMeshCombo->addItem("Capsule", RMJ_MESH_CAPSULE);
    m_spawnMeshCombo->addItem("Plane", RMJ_MESH_PLANE);
    ef->addRow("Mesh:", m_spawnMeshCombo);

    m_spawnMatCombo = new QComboBox(entTab);
    ef->addRow("Material:", m_spawnMatCombo);

    m_spawnX = makeSpin(-100, 100, 0.5); m_spawnX->setValue(0.0);
    m_spawnY = makeSpin(-10, 100, 0.5);  m_spawnY->setValue(4.0);
    m_spawnZ = makeSpin(-100, 100, 0.5); m_spawnZ->setValue(-2.0);
    auto* spPosRow = new QHBoxLayout();
    spPosRow->addWidget(m_spawnX);
    spPosRow->addWidget(m_spawnY);
    spPosRow->addWidget(m_spawnZ);
    ef->addRow("Spawn Pos:", spPosRow);

    m_spawnDynamic = new QCheckBox("Dynamic Rigid Body", entTab);
    m_spawnDynamic->setChecked(true);
    ef->addRow(m_spawnDynamic);

    auto* spawnEntBtn = new QPushButton("Spawn Entity", entTab);
    connect(spawnEntBtn, &QPushButton::clicked, this, &MainWindow::onSpawnEntity);
    ef->addRow(spawnEntBtn);
    spawnTabs->addTab(entTab, "Entity");

    /* Tab 2: Spawn Light & NPC */
    auto* actorTab = new QWidget(spawnTabs);
    auto* af = new QFormLayout(actorTab);
    m_spawnFactionCombo = new QComboBox(actorTab);
    m_spawnFactionCombo->addItem("Guard", RMJ_FACTION_GUARD);
    m_spawnFactionCombo->addItem("Raider", RMJ_FACTION_RAIDER);
    m_spawnFactionCombo->addItem("Civilian", RMJ_FACTION_CIVILIAN);
    af->addRow("NPC Faction:", m_spawnFactionCombo);

    auto* spawnNpcBtn = new QPushButton("Spawn Multi-Layer NPC", actorTab);
    connect(spawnNpcBtn, &QPushButton::clicked, this, &MainWindow::onSpawnNpc);
    af->addRow(spawnNpcBtn);

    auto* spawnLightBtn = new QPushButton("Add Point Light at Spawn Pos", actorTab);
    connect(spawnLightBtn, &QPushButton::clicked, this, &MainWindow::onSpawnLight);
    af->addRow(spawnLightBtn);
    spawnTabs->addTab(actorTab, "NPC / Light");

    vbox->addWidget(spawnTabs);
    vbox->addStretch(1);

    dock->setWidget(root);
    addDockWidget(Qt::LeftDockWidgetArea, dock);
}

void MainWindow::setupNpcDock() {
    auto* dock = new QDockWidget("Multi-Layer NPC Inspector (LOD / Skeleton / Perception / GOAP)", this);
    dock->setMinimumWidth(420);
    auto* root = new QWidget(dock);
    auto* vbox = new QVBoxLayout(root);

    m_npcTable = new QTableWidget(0, 7, root);
    m_npcTable->setHorizontalHeaderLabels({"ID", "Name", "Faction", "LOD", "HP", "Alert", "Goal"});
    m_npcTable->horizontalHeader()->setStretchLastSection(true);
    m_npcTable->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_npcTable->setSelectionMode(QAbstractItemView::SingleSelection);
    m_npcTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    vbox->addWidget(m_npcTable);

    auto* btnRow = new QHBoxLayout();
    auto* dmgBtn = new QPushButton("Headshot (2.5x DMG)", root);
    auto* ragBtn = new QPushButton("Enable Ragdoll", root);
    auto* sndBtn = new QPushButton("Emit Sound Stimulus", root);
    connect(dmgBtn, &QPushButton::clicked, this, &MainWindow::onDamageSelectedNpc);
    connect(ragBtn, &QPushButton::clicked, this, &MainWindow::onRagdollSelectedNpc);
    connect(sndBtn, &QPushButton::clicked, this, &MainWindow::onBroadcastSound);
    btnRow->addWidget(dmgBtn);
    btnRow->addWidget(ragBtn);
    btnRow->addWidget(sndBtn);
    vbox->addLayout(btnRow);

    dock->setWidget(root);
    addDockWidget(Qt::RightDockWidgetArea, dock);
}

void MainWindow::setupPhysicsDock() {
    auto* dock = new QDockWidget("High-Fidelity Physics & Raycast", this);
    auto* root = new QWidget(dock);
    auto* vbox = new QVBoxLayout(root);

    m_physStatsLabel = new QLabel("Bodies: 0", root);
    m_physStatsLabel->setWordWrap(true);
    vbox->addWidget(m_physStatsLabel);

    auto* gravRow = new QHBoxLayout();
    m_gravLabel = new QLabel("Gravity Y: -9.81", root);
    m_gravSlider = new QSlider(Qt::Horizontal, root);
    m_gravSlider->setRange(-250, 50);
    m_gravSlider->setValue(-98);
    connect(m_gravSlider, &QSlider::valueChanged, this, &MainWindow::onGravityChanged);
    gravRow->addWidget(m_gravLabel);
    gravRow->addWidget(m_gravSlider);
    vbox->addLayout(gravRow);

    auto* btnRow = new QHBoxLayout();
    auto* crateBtn = new QPushButton("Drop Crate", root);
    auto* sphereBtn = new QPushButton("Launch Sphere", root);
    auto* rayBtn = new QPushButton("Camera Raycast", root);
    connect(crateBtn, &QPushButton::clicked, this, &MainWindow::onDropCrate);
    connect(sphereBtn, &QPushButton::clicked, this, &MainWindow::onLaunchSphere);
    connect(rayBtn, &QPushButton::clicked, this, &MainWindow::onCameraRaycast);
    btnRow->addWidget(crateBtn);
    btnRow->addWidget(sphereBtn);
    btnRow->addWidget(rayBtn);
    vbox->addLayout(btnRow);

    m_rayResultLabel = new QLabel("Raycast: idle", root);
    vbox->addWidget(m_rayResultLabel);

    dock->setWidget(root);
    addDockWidget(Qt::RightDockWidgetArea, dock);
}

void MainWindow::setupConsoleDock() {
    auto* dock = new QDockWidget("GPU / Ray Tracing Capabilities & Console", this);
    dock->setMaximumHeight(210);
    auto* root = new QWidget(dock);
    auto* vbox = new QVBoxLayout(root);

    m_gpuCapsLabel = new QLabel("Probing GPU...", root);
    m_gpuCapsLabel->setWordWrap(true);
    vbox->addWidget(m_gpuCapsLabel);

    m_console = new QPlainTextEdit(root);
    m_console->setReadOnly(true);
    vbox->addWidget(m_console);

    dock->setWidget(root);
    addDockWidget(Qt::BottomDockWidgetArea, dock);
}

void MainWindow::logMessage(const QString& msg) {
    if (m_console) m_console->appendPlainText(msg);
}

void MainWindow::refreshAllPanels() {
    refreshOutliner();
    refreshNpcTable();
    refreshPhysicsStats();
    refreshGpuCaps();
}

void MainWindow::refreshOutliner() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;

    m_selMatCombo->clear();
    m_spawnMatCombo->clear();
    for (u32 i = 0; i < map->material_count; ++i) {
        const rmj_material& m = map->materials[i];
        QString label = QString("Mat %1 (rgb=%2,%3,%4)")
                            .arg(i)
                            .arg(m.albedo.x, 0, 'f', 1)
                            .arg(m.albedo.y, 0, 'f', 1)
                            .arg(m.albedo.z, 0, 'f', 1);
        m_selMatCombo->addItem(label, i);
        m_spawnMatCombo->addItem(label, i);
    }

    int prevRow = m_entityList->currentRow();
    m_entityList->clear();
    for (u32 i = 0; i < map->entity_count; ++i) {
        const rmj_map_entity& ent = map->entities[i];
        m_entityList->addItem(QString("#%1 %2 (%3)")
                                  .arg(ent.id)
                                  .arg(ent.name[0] ? ent.name : "entity")
                                  .arg(ent.is_static ? "Static" : "Dynamic"));
    }
    if (prevRow >= 0 && prevRow < m_entityList->count()) {
        m_entityList->setCurrentRow(prevRow);
    } else if (m_entityList->count() > 0) {
        m_entityList->setCurrentRow(0);
    }
}

void MainWindow::refreshNpcTable() {
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    if (!nw) return;

    u32 count = rmj_npc_count(nw);
    int prevRow = m_npcTable->currentRow();
    m_npcTable->setRowCount((int)count);

    for (u32 i = 0; i < count; ++i) {
        const rmj_npc* n = rmj_npc_at(nw, i);
        if (!n) continue;
        m_npcTable->setItem((int)i, 0, new QTableWidgetItem(QString::number(n->id)));
        m_npcTable->setItem((int)i, 1, new QTableWidgetItem(QString::fromUtf8(n->name)));
        m_npcTable->setItem((int)i, 2, new QTableWidgetItem(factionName(n->faction)));
        m_npcTable->setItem((int)i, 3, new QTableWidgetItem(lodName(n->lod)));
        m_npcTable->setItem((int)i, 4, new QTableWidgetItem(n->alive ? QString::number((int)n->health) : "RAGDOLL"));
        m_npcTable->setItem((int)i, 5, new QTableWidgetItem(QString::number(n->alertness, 'f', 2)));
        m_npcTable->setItem((int)i, 6, new QTableWidgetItem(n->alive ? goalName(n->active_goal) : "DEAD"));
    }

    if (prevRow >= 0 && prevRow < m_npcTable->rowCount()) {
        m_npcTable->selectRow(prevRow);
    }
}

void MainWindow::refreshPhysicsStats() {
    rmj_physics_stats ps = rmj_physics_get_stats(rmj_engine_get_physics(m_engine));
    m_physStatsLabel->setText(
        QString("Bodies: %1 (Active: %2) | Contacts: %3 | Joints: %4 | Substeps: %5 | Step: %6 ms")
            .arg(ps.body_count)
            .arg(ps.active_bodies)
            .arg(ps.contact_count)
            .arg(ps.joint_count)
            .arg(ps.substeps_last_step)
            .arg(ps.step_time_ms, 0, 'f', 3)
    );
}

void MainWindow::refreshGpuCaps() {
    rmj_engine_stats st = rmj_engine_get_stats(m_engine);
    double live_mb = (double)st.memory.total_live_bytes / (1024.0 * 1024.0);
    double peak_mb = (double)st.memory.total_peak_bytes / (1024.0 * 1024.0);

    QString zonesStr;
    u32 maxZones = st.profiler.zone_count < 5 ? st.profiler.zone_count : 5;
    for (u32 i = 0; i < maxZones; ++i) {
        if (!zonesStr.isEmpty()) zonesStr += " ";
        zonesStr += QString("%1:%2ms")
                        .arg(QString::fromUtf8(st.profiler.zones[i].name))
                        .arg(st.profiler.zones[i].last_ms, 0, 'f', 2);
    }

    m_gpuCapsLabel->setText(
        QString("Device: %1 (Vulkan %2.%3 | SW:%4 | AS:%5 | RT:%6 | HDR:ACES+CSM)\n"
                "Profiler: Frame %7 / %8 ms (%9) | Cull: %10/%11 vis (F:%12 O:%13) | Heap: %14 / %15 MB | [%16]")
            .arg(QString::fromUtf8(st.gpu.device_name))
            .arg(st.gpu.api_version_major)
            .arg(st.gpu.api_version_minor)
            .arg(st.gpu.is_software_device ? "Y" : "N")
            .arg(st.gpu.supports_acceleration_structure ? "Y" : "N")
            .arg(st.gpu.supports_ray_tracing_pipeline ? "Y" : "N")
            .arg(st.profiler.frame_ms, 0, 'f', 2)
            .arg(st.profiler.budget_ms, 0, 'f', 2)
            .arg(st.profiler.over_budget ? "OVER BUDGET" : "ON BUDGET")
            .arg(st.cull.visible_instances)
            .arg(st.cull.total_instances)
            .arg(st.cull.frustum_culled)
            .arg(st.cull.occlusion_culled)
            .arg(live_mb, 0, 'f', 2)
            .arg(peak_mb, 0, 'f', 2)
            .arg(zonesStr.isEmpty() ? "idle" : zonesStr)
    );
}

void MainWindow::onFrameStepped() {
    m_uiRefreshCounter++;
    if ((m_uiRefreshCounter % 10) == 0) {
        refreshNpcTable();
        refreshPhysicsStats();
        refreshGpuCaps();
    }
}

void MainWindow::onNewMap() {
    rmj_map* fresh = rmj_map_create("new_map");
    rmj_material m0{}; m0.albedo = {0.55f, 0.58f, 0.62f}; m0.roughness = 0.8f; m0.ior = 1.5f;
    rmj_material m1{}; m1.albedo = {0.85f, 0.20f, 0.18f}; m1.roughness = 0.4f; m1.ior = 1.5f;
    rmj_material m2{}; m2.albedo = {0.16f, 0.72f, 0.70f}; m2.roughness = 0.3f; m2.ior = 1.5f;
    rmj_material m3{}; m3.albedo = {0.92f, 0.94f, 0.96f}; m3.roughness = 0.08f; m3.metallic = 0.98f; m3.ior = 1.5f;
    rmj_map_add_material(fresh, &m0);
    rmj_map_add_material(fresh, &m1);
    rmj_map_add_material(fresh, &m2);
    rmj_map_add_material(fresh, &m3);

    rmj_map_entity flr{};
    std::snprintf(flr.name, sizeof(flr.name), "floor");
    flr.mesh_kind = RMJ_MESH_PLANE;
    flr.material_id = 0;
    flr.pos = {0.0f, 0.0f, 0.0f};
    flr.rot = rmj_quat_identity();
    flr.scale = {40.0f, 1.0f, 40.0f};
    flr.has_physics = true;
    flr.is_static = true;
    rmj_map_add_entity(fresh, &flr);

    rmj_pt_light lgt{};
    lgt.pos = {0.0f, 8.0f, 2.0f};
    lgt.radius = 0.8f;
    lgt.color = {1.0f, 0.95f, 0.9f};
    lgt.intensity = 45.0f;
    rmj_map_add_light(fresh, &lgt);

    rmj_engine_reload_world(m_engine, fresh);
    refreshAllPanels();
    logMessage("Created new empty map.");
}

void MainWindow::onOpenMap() {
    QString path = QFileDialog::getOpenFileName(this, "Open Ramanuj Map", QString(), "Ramanuj Map (*.rmjmap);;All Files (*)");
    if (path.isEmpty()) return;
    rmj_map* m = rmj_map_load(path.toUtf8().constData());
    if (!m) {
        QMessageBox::warning(this, "Load Failed", "Could not load .rmjmap file.");
        return;
    }
    rmj_engine_reload_world(m_engine, m);
    refreshAllPanels();
    logMessage(QString("Loaded map: %1").arg(path));
}

void MainWindow::onSaveMap() {
    QString path = QFileDialog::getSaveFileName(this, "Save Ramanuj Map", "world.rmjmap", "Ramanuj Map (*.rmjmap)");
    if (path.isEmpty()) return;
    if (rmj_map_save(rmj_engine_get_map(m_engine), path.toUtf8().constData())) {
        logMessage(QString("Saved map to: %1").arg(path));
    } else {
        QMessageBox::warning(this, "Save Failed", "Could not write .rmjmap file.");
    }
}

void MainWindow::onExportPpm() {
    QString path = QFileDialog::getSaveFileName(this, "Export Render PPM", "render.ppm", "PPM Image (*.ppm)");
    if (path.isEmpty()) return;
    u32 w = 0, h = 0;
    const u8* rgba = rmj_rhi_get_framebuffer_rgba8(rmj_engine_get_rhi(m_engine), &w, &h);
    if (!rgba || w == 0 || h == 0) return;
    FILE* f = std::fopen(path.toUtf8().constData(), "wb");
    if (!f) return;
    std::fprintf(f, "P6\n%u %u\n255\n", w, h);
    for (u32 i = 0; i < w * h; ++i) std::fwrite(&rgba[i * 4], 1, 3, f);
    std::fclose(f);
    logMessage(QString("Exported %1x%2 framebuffer to %3").arg(w).arg(h).arg(path));
}

void MainWindow::onResetDemo() {
    rmj_engine_reload_world(m_engine, rmj_map_build_default_demo());
    refreshAllPanels();
    logMessage("Reset demo arena map.");
}

void MainWindow::onRenderModeChanged(int idx) {
    rmj_render_mode mode = RMJ_RENDER_RASTER;
    if (idx == 1) mode = RMJ_RENDER_RAYTRACE;
    else if (idx == 2) mode = RMJ_RENDER_PATHTRACE;
    rmj_engine_set_render_mode(m_engine, mode);
    logMessage(QString("Switched render mode to %1").arg(m_modeCombo->currentText()));
}

void MainWindow::onResScaleChanged(int idx) {
    float s = m_scaleCombo->itemData(idx).toFloat();
    m_viewport->setResolutionScale(s);
}

void MainWindow::onPlayPauseToggled(bool checked) {
    rmj_engine_set_paused(m_engine, checked);
    m_playPauseBtn->setText(checked ? "Resume Sim" : "Pause Sim");
}

void MainWindow::onStepFrame() {
    rmj_engine_step_sim_only(m_engine, 1.0f / 60.0f);
    refreshNpcTable();
    refreshPhysicsStats();
}

void MainWindow::onTimeOfDayChanged(int value) {
    f32 hr = (f32)value / 10.0f;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (map) map->time_of_day_hours = hr;
    int hh = (int)hr;
    int mm = (int)((hr - hh) * 60.0f);
    m_todLabel->setText(QString("Time: %1:%2").arg(hh, 2, 10, QChar('0')).arg(mm, 2, 10, QChar('0')));
}

void MainWindow::onEntitySelected(int row) {
    m_selectedEntityIdx = row;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || row < 0 || (u32)row >= map->entity_count) return;
    const rmj_map_entity& ent = map->entities[row];
    m_selPosX->setValue(ent.pos.x);
    m_selPosY->setValue(ent.pos.y);
    m_selPosZ->setValue(ent.pos.z);
    m_selScaleX->setValue(ent.scale.x);
    m_selScaleY->setValue(ent.scale.y);
    m_selScaleZ->setValue(ent.scale.z);
    if ((int)ent.material_id < m_selMatCombo->count()) {
        m_selMatCombo->setCurrentIndex((int)ent.material_id);
    }
}

void MainWindow::onApplyEntityTransform() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || m_selectedEntityIdx < 0 || (u32)m_selectedEntityIdx >= map->entity_count) return;
    rmj_map_entity& ent = map->entities[m_selectedEntityIdx];
    ent.pos = rmj_v3((f32)m_selPosX->value(), (f32)m_selPosY->value(), (f32)m_selPosZ->value());
    ent.scale = rmj_v3((f32)m_selScaleX->value(), (f32)m_selScaleY->value(), (f32)m_selScaleZ->value());
    ent.material_id = (u32)m_selMatCombo->currentData().toUInt();

    if (ent.physics_body_id) {
        rmj_rigid_body* rb = rmj_physics_get_body(rmj_engine_get_physics(m_engine), ent.physics_body_id);
        if (rb) {
            rb->pos = ent.pos;
            rb->vel = rmj_v3(0, 0, 0);
        }
    }
    rmj_engine_mark_scene_dirty(m_engine);
    logMessage(QString("Updated entity #%1 '%2'").arg(ent.id).arg(ent.name));
}

void MainWindow::onSpawnEntity() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
    if (!map || !phys) return;

    rmj_map_entity ent{};
    std::snprintf(ent.name, sizeof(ent.name), "builder_%u", map->entity_count + 1);
    ent.mesh_kind = (rmj_entity_mesh_kind)m_spawnMeshCombo->currentData().toInt();
    ent.material_id = (u32)m_spawnMatCombo->currentData().toUInt();
    ent.pos = rmj_v3((f32)m_spawnX->value(), (f32)m_spawnY->value(), (f32)m_spawnZ->value());
    ent.rot = rmj_quat_identity();
    ent.scale = rmj_v3(1.0f, 1.0f, 1.0f);
    ent.has_physics = true;
    ent.is_static = !m_spawnDynamic->isChecked();
    ent.mass = 3.0f;
    ent.restitution = 0.35f;
    ent.friction = 0.6f;

    rmj_map_add_entity(map, &ent);
    /* Populate physics body for the newly appended entity */
    rmj_map_entity* stored = &map->entities[map->entity_count - 1];
    rmj_rigid_body rb{};
    rb.pos = stored->pos;
    rb.rot = stored->rot;
    rb.flags = stored->is_static ? RMJ_BODY_STATIC : RMJ_BODY_DYNAMIC;
    rb.mass = stored->mass;
    rb.restitution = stored->restitution;
    rb.friction = stored->friction;
    if (stored->mesh_kind == RMJ_MESH_SPHERE) {
        rb.collider.type = RMJ_SHAPE_SPHERE;
        rb.collider.data.sphere.radius = 0.5f;
    } else if (stored->mesh_kind == RMJ_MESH_CAPSULE) {
        rb.collider.type = RMJ_SHAPE_CAPSULE;
        rb.collider.data.capsule.radius = 0.25f;
        rb.collider.data.capsule.half_height = 0.25f;
    } else {
        rb.collider.type = RMJ_SHAPE_BOX;
        rb.collider.data.box.half_extents = rmj_v3(0.5f, 0.5f, 0.5f);
    }
    stored->physics_body_id = rmj_physics_add_body(phys, &rb);

    rmj_engine_mark_scene_dirty(m_engine);
    refreshOutliner();
    logMessage(QString("Spawned %1 at (%2, %3, %4)").arg(stored->name).arg(stored->pos.x).arg(stored->pos.y).arg(stored->pos.z));
}

void MainWindow::onSpawnLight() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;
    rmj_pt_light lgt{
        .pos = rmj_v3((f32)m_spawnX->value(), (f32)m_spawnY->value(), (f32)m_spawnZ->value()),
        .radius = 0.6f,
        .color = {1.0f, 0.88f, 0.72f},
        .intensity = 28.0f
    };
    rmj_map_add_light(map, &lgt);
    rmj_engine_mark_scene_dirty(m_engine);
    logMessage(QString("Added point light #%1").arg(map->light_count));
}

void MainWindow::onSpawnNpc() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
    if (!map || !nw) return;

    rmj_map_npc_spawn sp{};
    std::snprintf(sp.name, sizeof(sp.name), "npc_%u", rmj_npc_count(nw) + 1);
    sp.faction = m_spawnFactionCombo->currentData().toUInt();
    sp.pos = rmj_v3((f32)m_spawnX->value(), (f32)m_spawnY->value(), (f32)m_spawnZ->value());
    sp.patrol_a = sp.pos;
    sp.patrol_b = rmj_v3_add(sp.pos, rmj_v3(4.0f, 0.0f, 0.0f));
    rmj_map_add_npc_spawn(map, &sp);
    u32 id = rmj_npc_spawn(nw, &sp, phys);
    rmj_engine_mark_scene_dirty(m_engine);
    refreshNpcTable();
    logMessage(QString("Spawned multi-layer NPC #%1 '%2'").arg(id).arg(sp.name));
}

void MainWindow::onDamageSelectedNpc() {
    int row = m_npcTable->currentRow();
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    if (!nw || row < 0 || (u32)row >= rmj_npc_count(nw)) return;
    const rmj_npc* npc = rmj_npc_at(nw, (u32)row);
    bool lethal = rmj_npc_apply_damage(nw, npc->id, RMJ_BONE_HEAD, 65.0f,
                                       rmj_v3(12.0f, 4.0f, 0.0f), rmj_engine_get_physics(m_engine));
    refreshNpcTable();
    logMessage(QString("Applied headshot (2.5x) to '%1' -> %2")
                   .arg(npc->name)
                   .arg(lethal ? "LETHAL RAGDOLL" : "WOUNDED"));
}

void MainWindow::onRagdollSelectedNpc() {
    int row = m_npcTable->currentRow();
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    if (!nw || row < 0 || (u32)row >= rmj_npc_count(nw)) return;
    const rmj_npc* npc = rmj_npc_at(nw, (u32)row);
    rmj_npc_enable_ragdoll(nw, npc->id, rmj_engine_get_physics(m_engine));
    refreshNpcTable();
    logMessage(QString("Activated ragdoll joints for NPC '%1'").arg(npc->name));
}

void MainWindow::onBroadcastSound() {
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    rmj_vec3 cam{};
    rmj_engine_get_camera(m_engine, &cam, nullptr, nullptr);
    rmj_npc_emit_sound_event(nw, cam, 22.0f, 9999, RMJ_FACTION_RAIDER);
    refreshNpcTable();
    logMessage(QString("Broadcast sound stimulus at (%1, %2, %3)").arg(cam.x, 0, 'f', 1).arg(cam.y, 0, 'f', 1).arg(cam.z, 0, 'f', 1));
}

void MainWindow::onGravityChanged(int value) {
    f32 gy = (f32)value / 10.0f;
    rmj_physics_set_gravity(rmj_engine_get_physics(m_engine), rmj_v3(0.0f, gy, 0.0f));
    m_gravLabel->setText(QString("Gravity Y: %1").arg(gy, 0, 'f', 2));
}

void MainWindow::onDropCrate() {
    m_spawnMeshCombo->setCurrentIndex(0);
    m_spawnDynamic->setChecked(true);
    m_spawnX->setValue(0.2);
    m_spawnY->setValue(5.5);
    m_spawnZ->setValue(-2.5);
    onSpawnEntity();
}

void MainWindow::onLaunchSphere() {
    rmj_vec3 cam{};
    f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
    rmj_vec3 fwd = {
        -std::sin(yaw) * std::cos(pitch),
        std::sin(pitch),
        -std::cos(yaw) * std::cos(pitch)
    };
    rmj_vec3 spawn = rmj_v3_add(cam, rmj_v3_scale(fwd, 2.0f));

    m_spawnMeshCombo->setCurrentIndex(1);
    m_spawnDynamic->setChecked(true);
    m_spawnX->setValue(spawn.x);
    m_spawnY->setValue(spawn.y);
    m_spawnZ->setValue(spawn.z);
    onSpawnEntity();

    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_map_entity* stored = &map->entities[map->entity_count - 1];
    rmj_rigid_body* rb = rmj_physics_get_body(rmj_engine_get_physics(m_engine), stored->physics_body_id);
    if (rb) rb->vel = rmj_v3_scale(fwd, 16.0f);
    logMessage("Launched physics impulse sphere from camera.");
}

void MainWindow::onCameraRaycast() {
    rmj_vec3 cam{};
    f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
    rmj_vec3 raw_fwd{
        -std::sin(yaw) * std::cos(pitch),
        std::sin(pitch),
        -std::cos(yaw) * std::cos(pitch)
    };
    rmj_vec3 fwd = rmj_v3_norm(raw_fwd);
    rmj_ray ray{cam, fwd, 0.05f, 150.0f};
    rmj_physics_hit hit = rmj_physics_raycast(rmj_engine_get_physics(m_engine), ray, 0xFFFFFFFFu, 0);
    m_viewport->setLastRaycastResult(hit);
    if (hit.hit) {
        m_rayResultLabel->setText(QString("Hit Body #%1 @ %2m (%3, %4, %5)")
                                      .arg(hit.body_id)
                                      .arg(hit.distance, 0, 'f', 2)
                                      .arg(hit.point.x, 0, 'f', 1)
                                      .arg(hit.point.y, 0, 'f', 1)
                                      .arg(hit.point.z, 0, 'f', 1));
    } else {
        m_rayResultLabel->setText("Raycast: no hit");
    }
}
