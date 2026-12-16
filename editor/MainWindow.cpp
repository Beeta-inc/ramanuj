#include "MainWindow.hpp"
#include "BrandAssets.hpp"

#include <QAction>
#include <QApplication>
#include <QColorDialog>
#include <QDialog>
#include <QDockWidget>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeySequence>
#include <QMenuBar>
#include <QMessageBox>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QTabWidget>
#include <QToolBar>
#include <QVBoxLayout>
#include <cmath>
#include <cstdio>

namespace {
struct ScopedUiLock {
    int& depth;
    explicit ScopedUiLock(int& d) : depth(d) { ++depth; }
    ~ScopedUiLock() { --depth; }
};
}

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

static rmj_quat eulerDegToQuat(double yawDeg, double pitchDeg, double rollDeg) {
    constexpr float d2r = RMJ_PI / 180.0f;
    rmj_quat qy = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), (float)yawDeg * d2r);
    rmj_quat qx = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0), (float)pitchDeg * d2r);
    rmj_quat qz = rmj_quat_from_axis_angle(rmj_v3(0, 0, 1), (float)rollDeg * d2r);
    return rmj_quat_norm(rmj_quat_mul(qy, rmj_quat_mul(qx, qz)));
}

static void quatToEulerDeg(rmj_quat q, double& outYaw, double& outPitch, double& outRoll) {
    q = rmj_quat_norm(q);
    float sinp = 2.0f * (q.w * q.x - q.y * q.z);
    float pitch = (std::fabs(sinp) >= 1.0f) ? std::copysign(RMJ_PI * 0.5f, sinp) : std::asin(sinp);
    float yaw = std::atan2(2.0f * (q.w * q.y + q.z * q.x), 1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    float roll = std::atan2(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.z * q.z + q.x * q.x));
    constexpr float r2d = 180.0f / RMJ_PI;
    outYaw = yaw * r2d;
    outPitch = pitch * r2d;
    outRoll = roll * r2d;
}

MainWindow::MainWindow(rmj_engine* engine, QWidget* parent)
    : QMainWindow(parent), m_engine(engine) {
    setWindowTitle("Ramanuj Engine Designer — HDR PBR / CSM / Vulkan / Multi-Layer NPC");
    resize(1580, 940);

    m_undoStack = new QUndoStack(this);
    QIcon brandIcon = rmj_ui::buildMonogramIcon();
    if (!brandIcon.isNull()) {
        setWindowIcon(brandIcon);
    }

    m_viewport = new ViewportWidget(m_engine, this);
    setCentralWidget(m_viewport);

    connect(m_viewport, &ViewportWidget::frameStepped, this, &MainWindow::onFrameStepped);
    connect(m_viewport, &ViewportWidget::entityPicked, this, &MainWindow::onViewportEntityPicked);
    connect(m_viewport, &ViewportWidget::gizmoModeRequested, this, &MainWindow::onGizmoModeSelected);
    connect(m_viewport, &ViewportWidget::entityDragging, this, &MainWindow::onViewportGizmoDragging);
    connect(m_viewport, &ViewportWidget::entityTransformCommitted, this, &MainWindow::onViewportTransformCommitted);
    connect(m_viewport, &ViewportWidget::deleteRequested, this, &MainWindow::onDeleteSelected);
    connect(m_viewport, &ViewportWidget::duplicateRequested, this, &MainWindow::onDuplicateSelected);
    connect(m_viewport, &ViewportWidget::renderModeShortcut, this, [this](int idx) {
        if (m_modeCombo && idx >= 0 && idx < m_modeCombo->count()) {
            m_modeCombo->setCurrentIndex(idx);
        }
    });

    setupMenusAndToolbar();
    setupOutlinerDock();
    setupDetailsAndSystemsDock();
    setupProfilerConsoleDock();

    /* Default to Edit-Paused so objects stay editable until Play (PIE) or Resume Sim */
    rmj_engine_set_paused(m_engine, true);
    onTimeOfDayChanged(140);
    refreshAllPanels();
    if (m_entityList->count() > 1) {
        m_entityList->setCurrentRow(1);
    }

    logMessage("Ramanuj Designer ready — Edit mode active (Press ▶ Play for PIE simulation with full rollback).");
    statusBar()->showMessage("Edit Mode | Left-click viewport to pick, W/E gizmos, Ctrl+Z/Y Undo/Redo, ▶ Play PIE");
}

MainWindow::~MainWindow() {
    if (m_pieSnapshot) {
        rmj_map_destroy(m_pieSnapshot);
        m_pieSnapshot = nullptr;
    }
}

void MainWindow::setupMenusAndToolbar() {
    QMenu* fileMenu = menuBar()->addMenu("&File");
    fileMenu->addAction("New Empty Map", QKeySequence::New, this, &MainWindow::onNewMap);
    fileMenu->addAction("Open .rmjmap...", QKeySequence::Open, this, &MainWindow::onOpenMap);
    fileMenu->addAction("Save .rmjmap...", QKeySequence::Save, this, &MainWindow::onSaveMap);
    fileMenu->addSeparator();
    fileMenu->addAction("Export Render (PPM)...", this, &MainWindow::onExportPpm);
    fileMenu->addSeparator();
    fileMenu->addAction("Reset Demo Arena", this, &MainWindow::onResetDemo);
    fileMenu->addAction("Exit", QKeySequence::Quit, this, &QWidget::close);

    QMenu* editMenu = menuBar()->addMenu("&Edit");
    QAction* undoAct = m_undoStack->createUndoAction(this, "&Undo");
    undoAct->setShortcut(QKeySequence::Undo);
    QAction* redoAct = m_undoStack->createRedoAction(this, "&Redo");
    redoAct->setShortcut(QKeySequence("Ctrl+Y"));
    editMenu->addAction(undoAct);
    editMenu->addAction(redoAct);
    editMenu->addSeparator();
    editMenu->addAction("Duplicate Selected", QKeySequence("Ctrl+D"), this, &MainWindow::onDuplicateSelected);
    editMenu->addAction("Delete Selected", QKeySequence(Qt::Key_Delete), this, &MainWindow::onDeleteSelected);
    editMenu->addSeparator();
    editMenu->addAction("Focus Selected (F)", QKeySequence(Qt::Key_F), this, &MainWindow::onFocusSelected);
    editMenu->addAction("Reset Camera", this, [this]() { m_viewport->resetCamera(); });

    QMenu* toolsMenu = menuBar()->addMenu("&Tools");
    toolsMenu->addAction("Hot-Reload Shaders (Ctrl+R)", QKeySequence("Ctrl+R"), this, &MainWindow::onReloadShaders);
    toolsMenu->addSeparator();
    toolsMenu->addAction("Drop Physics Crate", this, &MainWindow::onDropCrate);
    toolsMenu->addAction("Launch Impulse Sphere", this, &MainWindow::onLaunchSphere);
    toolsMenu->addAction("Emit NPC Sound Stimulus", this, &MainWindow::onBroadcastSound);

    QMenu* viewMenu = menuBar()->addMenu("&View");
    QAction* hudAct = viewMenu->addAction("Show Viewport HUD Overlay");
    hudAct->setCheckable(true);
    hudAct->setChecked(true);
    connect(hudAct, &QAction::toggled, m_viewport, &ViewportWidget::setShowHud);

    QMenu* helpMenu = menuBar()->addMenu("&Help");
    helpMenu->addAction("About Ramanuj Engine...", this, &MainWindow::onShowAbout);

    QToolBar* tb = addToolBar("Main Studio Toolbar");
    tb->setMovable(false);

    /* Studio brand chip built from editor/assets/ramanujlogo.png monogram */
    auto* brandBtn = new QPushButton(" RAMANUJ", tb);
    QIcon tbLogo = rmj_ui::buildMonogramIcon();
    if (!tbLogo.isNull()) {
        brandBtn->setIcon(tbLogo);
        brandBtn->setIconSize(QSize(22, 22));
    }
    brandBtn->setToolTip("About Ramanuj Engine & GPU Capabilities");
    brandBtn->setStyleSheet(
        "QPushButton { background-color: #12161d; color: #f1f5f9; border: 1px solid #2c3545; "
        "border-radius: 5px; padding: 3px 9px; font-weight: 800; letter-spacing: 1px; }"
        "QPushButton:hover { border-color: #2e8bff; background-color: #19212e; }"
    );
    connect(brandBtn, &QPushButton::clicked, this, &MainWindow::onShowAbout);
    tb->addWidget(brandBtn);
    tb->addSeparator();

    /* Gizmo tool buttons */
    m_toolSelectBtn = new QPushButton("Select (Q)", tb);
    m_toolMoveBtn   = new QPushButton("Move (W)", tb);
    m_toolScaleBtn  = new QPushButton("Scale (E)", tb);
    m_toolSelectBtn->setCheckable(true);
    m_toolMoveBtn->setCheckable(true);
    m_toolScaleBtn->setCheckable(true);
    m_toolMoveBtn->setChecked(true);
    connect(m_toolSelectBtn, &QPushButton::clicked, this, [this]() { onGizmoModeSelected(ViewportWidget::GizmoMode::Select); });
    connect(m_toolMoveBtn,   &QPushButton::clicked, this, [this]() { onGizmoModeSelected(ViewportWidget::GizmoMode::Move); });
    connect(m_toolScaleBtn,  &QPushButton::clicked, this, [this]() { onGizmoModeSelected(ViewportWidget::GizmoMode::Scale); });
    tb->addWidget(m_toolSelectBtn);
    tb->addWidget(m_toolMoveBtn);
    tb->addWidget(m_toolScaleBtn);

    m_snapCheck = new QCheckBox("Snap 0.25m", tb);
    connect(m_snapCheck, &QCheckBox::toggled, this, &MainWindow::onGridSnapToggled);
    tb->addWidget(m_snapCheck);

    tb->addSeparator();

    /* PIE Play/Stop + Sim Controls */
    m_pieBtn = new QPushButton("▶ Play (PIE)", tb);
    m_pieBtn->setObjectName("piePlayBtn");
    m_pieBtn->setCheckable(true);
    m_pieBtn->setToolTip("Play In Editor: snapshots map before simulation and rolls back cleanly on Stop");
    connect(m_pieBtn, &QPushButton::toggled, this, &MainWindow::onPieToggled);
    tb->addWidget(m_pieBtn);

    m_playPauseBtn = new QPushButton("Resume Sim", tb);
    m_playPauseBtn->setCheckable(true);
    m_playPauseBtn->setChecked(true);
    connect(m_playPauseBtn, &QPushButton::toggled, this, &MainWindow::onPlayPauseToggled);
    tb->addWidget(m_playPauseBtn);

    auto* stepBtn = new QPushButton("Step 16ms", tb);
    connect(stepBtn, &QPushButton::clicked, this, &MainWindow::onStepFrame);
    tb->addWidget(stepBtn);

    tb->addSeparator();

    /* Render Mode + Resolution Scale */
    tb->addWidget(new QLabel(" Mode: ", tb));
    m_modeCombo = new QComboBox(tb);
    m_modeCombo->addItem("Raster (HDR PBR + CSM)");
    m_modeCombo->addItem("Raytrace (BVH / HW RT)");
    m_modeCombo->addItem("Path Trace (MC GI)");
    connect(m_modeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onRenderModeChanged);
    tb->addWidget(m_modeCombo);

    tb->addWidget(new QLabel(" Scale: ", tb));
    m_scaleCombo = new QComboBox(tb);
    m_scaleCombo->addItem("100%", 1.0f);
    m_scaleCombo->addItem("75%",  0.75f);
    m_scaleCombo->addItem("50%",  0.50f);
    m_scaleCombo->addItem("35%",  0.35f);
    m_scaleCombo->setCurrentIndex(1);
    connect(m_scaleCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onResScaleChanged);
    tb->addWidget(m_scaleCombo);

    tb->addSeparator();

    auto* undoBtn = new QPushButton("↶ Undo", tb);
    auto* redoBtn = new QPushButton("↷ Redo", tb);
    connect(undoBtn, &QPushButton::clicked, m_undoStack, &QUndoStack::undo);
    connect(redoBtn, &QPushButton::clicked, m_undoStack, &QUndoStack::redo);
    tb->addWidget(undoBtn);
    tb->addWidget(redoBtn);

    auto* shaderBtn = new QPushButton("⟳ Shaders", tb);
    connect(shaderBtn, &QPushButton::clicked, this, &MainWindow::onReloadShaders);
    tb->addWidget(shaderBtn);
}

void MainWindow::setupOutlinerDock() {
    m_outlinerDock = new QDockWidget("WORLD OUTLINER & PLACEMENT", this);
    m_outlinerDock->setMinimumWidth(315);
    auto* root = new QWidget(m_outlinerDock);
    auto* vbox = new QVBoxLayout(root);
    vbox->setSpacing(8);

    m_outlinerFilter = new QLineEdit(root);
    m_outlinerFilter->setPlaceholderText("Filter entities by name...");
    m_outlinerFilter->setClearButtonEnabled(true);
    connect(m_outlinerFilter, &QLineEdit::textChanged, this, &MainWindow::onOutlinerFilterChanged);
    vbox->addWidget(m_outlinerFilter);

    m_entityList = new QListWidget(root);
    m_entityList->setMinimumHeight(210);
    connect(m_entityList, &QListWidget::currentRowChanged, this, &MainWindow::onEntitySelected);
    vbox->addWidget(m_entityList, 1);

    auto* actRow = new QHBoxLayout();
    auto* focusBtn = new QPushButton("Focus (F)", root);
    auto* dupBtn   = new QPushButton("Duplicate", root);
    auto* delBtn   = new QPushButton("Delete", root);
    delBtn->setObjectName("dangerBtn");
    connect(focusBtn, &QPushButton::clicked, this, &MainWindow::onFocusSelected);
    connect(dupBtn,   &QPushButton::clicked, this, &MainWindow::onDuplicateSelected);
    connect(delBtn,   &QPushButton::clicked, this, &MainWindow::onDeleteSelected);
    actRow->addWidget(focusBtn);
    actRow->addWidget(dupBtn);
    actRow->addWidget(delBtn);
    vbox->addLayout(actRow);

    /* Quick-Spawn Strip */
    auto* quickBox = new QGroupBox("Quick Add at Camera", root);
    auto* qrow = new QHBoxLayout(quickBox);
    auto* addCubeBtn   = new QPushButton("+ Cube", quickBox);
    auto* addSphereBtn = new QPushButton("+ Sphere", quickBox);
    auto* addLightBtn  = new QPushButton("+ Light", quickBox);
    connect(addCubeBtn,   &QPushButton::clicked, this, [this]() { onSpawnAtCamera(RMJ_MESH_CUBE); });
    connect(addSphereBtn, &QPushButton::clicked, this, [this]() { onSpawnAtCamera(RMJ_MESH_SPHERE); });
    connect(addLightBtn,  &QPushButton::clicked, this, &MainWindow::onSpawnLight);
    qrow->addWidget(addCubeBtn);
    qrow->addWidget(addSphereBtn);
    qrow->addWidget(addLightBtn);
    vbox->addWidget(quickBox);

    /* Exact Coordinate Spawner */
    auto* placeBox = new QGroupBox("Exact Placer (Entity & NPC)", root);
    auto* pf = new QFormLayout(placeBox);
    auto makeSpin = [placeBox](double lo, double hi, double step) {
        auto* s = new QDoubleSpinBox(placeBox);
        s->setRange(lo, hi);
        s->setSingleStep(step);
        s->setDecimals(2);
        return s;
    };

    m_spawnMeshCombo = new QComboBox(placeBox);
    m_spawnMeshCombo->addItem("Cube", RMJ_MESH_CUBE);
    m_spawnMeshCombo->addItem("Sphere", RMJ_MESH_SPHERE);
    m_spawnMeshCombo->addItem("Capsule", RMJ_MESH_CAPSULE);
    m_spawnMeshCombo->addItem("Plane", RMJ_MESH_PLANE);
    pf->addRow("Mesh:", m_spawnMeshCombo);

    m_spawnMatCombo = new QComboBox(placeBox);
    pf->addRow("Material:", m_spawnMatCombo);

    m_spawnX = makeSpin(-100, 100, 0.5); m_spawnX->setValue(0.0);
    m_spawnY = makeSpin(-10, 100, 0.5);  m_spawnY->setValue(3.5);
    m_spawnZ = makeSpin(-100, 100, 0.5); m_spawnZ->setValue(-2.0);
    auto* spRow = new QHBoxLayout();
    spRow->addWidget(m_spawnX);
    spRow->addWidget(m_spawnY);
    spRow->addWidget(m_spawnZ);
    pf->addRow("XYZ:", spRow);

    m_spawnDynamic = new QCheckBox("Dynamic Rigid Body", placeBox);
    m_spawnDynamic->setChecked(true);
    pf->addRow(m_spawnDynamic);

    auto* spawnEntBtn = new QPushButton("Spawn Entity at XYZ", placeBox);
    spawnEntBtn->setObjectName("accentBtn");
    connect(spawnEntBtn, &QPushButton::clicked, this, &MainWindow::onSpawnEntity);
    pf->addRow(spawnEntBtn);

    m_spawnFactionCombo = new QComboBox(placeBox);
    m_spawnFactionCombo->addItem("Guard", RMJ_FACTION_GUARD);
    m_spawnFactionCombo->addItem("Raider", RMJ_FACTION_RAIDER);
    m_spawnFactionCombo->addItem("Civilian", RMJ_FACTION_CIVILIAN);
    auto* npcRow = new QHBoxLayout();
    npcRow->addWidget(m_spawnFactionCombo, 1);
    auto* spawnNpcBtn = new QPushButton("+ NPC", placeBox);
    connect(spawnNpcBtn, &QPushButton::clicked, this, &MainWindow::onSpawnNpc);
    npcRow->addWidget(spawnNpcBtn);
    pf->addRow("NPC:", npcRow);

    vbox->addWidget(placeBox);
    m_outlinerDock->setWidget(root);
    addDockWidget(Qt::LeftDockWidgetArea, m_outlinerDock);
}

void MainWindow::setupDetailsAndSystemsDock() {
    m_detailsDock = new QDockWidget("DETAILS, PBR MATERIALS, LIGHTING & SYSTEMS", this);
    m_detailsDock->setMinimumWidth(410);
    auto* tabs = new QTabWidget(m_detailsDock);

    /* TAB 1: Details + Live PBR Material Editor */
    auto* detTab = new QWidget(tabs);
    auto* dvbox = new QVBoxLayout(detTab);

    auto makeSpin = [detTab](double lo, double hi, double step) {
        auto* s = new QDoubleSpinBox(detTab);
        s->setRange(lo, hi);
        s->setSingleStep(step);
        s->setDecimals(2);
        return s;
    };

    m_selTitleLabel = new QLabel("No Entity Selected", detTab);
    m_selTitleLabel->setStyleSheet("font-weight: 700; color: #93c5fd; font-size: 12px;");
    dvbox->addWidget(m_selTitleLabel);

    auto* trGroup = new QGroupBox("Transform & Physics Component", detTab);
    auto* tf = new QFormLayout(trGroup);

    m_selPosX = makeSpin(-200, 200, 0.25);
    m_selPosY = makeSpin(-50, 200, 0.25);
    m_selPosZ = makeSpin(-200, 200, 0.25);
    auto* pr = new QHBoxLayout();
    pr->addWidget(m_selPosX); pr->addWidget(m_selPosY); pr->addWidget(m_selPosZ);
    tf->addRow("Location:", pr);

    m_selRotYaw   = makeSpin(-180, 180, 5.0);
    m_selRotPitch = makeSpin(-180, 180, 5.0);
    m_selRotRoll  = makeSpin(-180, 180, 5.0);
    auto* rr = new QHBoxLayout();
    rr->addWidget(m_selRotYaw); rr->addWidget(m_selRotPitch); rr->addWidget(m_selRotRoll);
    tf->addRow("Rotation (YPR°):", rr);

    m_selScaleX = makeSpin(0.1, 100, 0.25);
    m_selScaleY = makeSpin(0.1, 100, 0.25);
    m_selScaleZ = makeSpin(0.1, 100, 0.25);
    auto* sr = new QHBoxLayout();
    sr->addWidget(m_selScaleX); sr->addWidget(m_selScaleY); sr->addWidget(m_selScaleZ);
    tf->addRow("Scale:", sr);

    m_selStaticCheck = new QCheckBox("Static Collider", trGroup);
    tf->addRow("Mobility:", m_selStaticCheck);

    m_selMatCombo = new QComboBox(trGroup);
    tf->addRow("Assigned Material:", m_selMatCombo);

    for (auto* sp : {m_selPosX, m_selPosY, m_selPosZ, m_selRotYaw, m_selRotPitch, m_selRotRoll, m_selScaleX, m_selScaleY, m_selScaleZ}) {
        connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MainWindow::onApplyEntityInspector);
    }
    connect(m_selStaticCheck, &QCheckBox::toggled, this, &MainWindow::onApplyEntityInspector);
    connect(m_selMatCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
        if (m_uiUpdateDepth > 0) return;
        onApplyEntityInspector();
        populateMaterialInspector();
    });

    dvbox->addWidget(trGroup);

    auto* matGroup = new QGroupBox("PBR Material Editor (Cook-Torrance GGX)", detTab);
    auto* mf = new QFormLayout(matGroup);

    m_matColorBtn = new QPushButton("Pick Albedo Color", matGroup);
    connect(m_matColorBtn, &QPushButton::clicked, this, &MainWindow::onPickMaterialColor);
    mf->addRow("Base Albedo:", m_matColorBtn);

    auto* rRow = new QHBoxLayout();
    m_matRoughSlider = new QSlider(Qt::Horizontal, matGroup);
    m_matRoughSlider->setRange(5, 100);
    m_matRoughLabel = new QLabel("0.50", matGroup);
    m_matRoughLabel->setMinimumWidth(36);
    rRow->addWidget(m_matRoughSlider, 1); rRow->addWidget(m_matRoughLabel);
    mf->addRow("Roughness:", rRow);

    auto* mRow = new QHBoxLayout();
    m_matMetalSlider = new QSlider(Qt::Horizontal, matGroup);
    m_matMetalSlider->setRange(0, 100);
    m_matMetalLabel = new QLabel("0.00", matGroup);
    m_matMetalLabel->setMinimumWidth(36);
    mRow->addWidget(m_matMetalSlider, 1); mRow->addWidget(m_matMetalLabel);
    mf->addRow("Metallic:", mRow);

    m_matEmitR = makeSpin(0.0, 25.0, 0.5);
    m_matEmitG = makeSpin(0.0, 25.0, 0.5);
    m_matEmitB = makeSpin(0.0, 25.0, 0.5);
    auto* emRow = new QHBoxLayout();
    emRow->addWidget(m_matEmitR); emRow->addWidget(m_matEmitG); emRow->addWidget(m_matEmitB);
    mf->addRow("HDR Emission:", emRow);

    m_matIorSpin = makeSpin(1.0, 3.0, 0.05);
    mf->addRow("Refractive IOR:", m_matIorSpin);

    connect(m_matRoughSlider, &QSlider::valueChanged, this, &MainWindow::onApplyMaterialEdits);
    connect(m_matMetalSlider, &QSlider::valueChanged, this, &MainWindow::onApplyMaterialEdits);
    connect(m_matEmitR, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MainWindow::onApplyMaterialEdits);
    connect(m_matEmitG, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MainWindow::onApplyMaterialEdits);
    connect(m_matEmitB, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MainWindow::onApplyMaterialEdits);
    connect(m_matIorSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MainWindow::onApplyMaterialEdits);

    dvbox->addWidget(matGroup);
    dvbox->addStretch(1);
    tabs->addTab(detTab, "Details & PBR");

    /* TAB 2: World, CSM Sun & HDR Post-Process */
    auto* worldTab = new QWidget(tabs);
    auto* wvbox = new QVBoxLayout(worldTab);

    auto* sunGroup = new QGroupBox("Directional Sun & Cascaded Shadow Maps (CSM)", worldTab);
    auto* sf = new QFormLayout(sunGroup);

    auto* todRow = new QHBoxLayout();
    m_todSlider = new QSlider(Qt::Horizontal, sunGroup);
    m_todSlider->setRange(0, 240);
    m_todSlider->setValue(140);
    m_todLabel = new QLabel("14:00", sunGroup);
    m_todLabel->setMinimumWidth(44);
    connect(m_todSlider, &QSlider::valueChanged, this, &MainWindow::onTimeOfDayChanged);
    todRow->addWidget(m_todSlider, 1); todRow->addWidget(m_todLabel);
    sf->addRow("Time of Day:", todRow);

    auto* siRow = new QHBoxLayout();
    m_sunIntSlider = new QSlider(Qt::Horizontal, sunGroup);
    m_sunIntSlider->setRange(0, 100);
    m_sunIntSlider->setValue(32);
    m_sunIntLabel = new QLabel("3.2", sunGroup);
    m_sunIntLabel->setMinimumWidth(44);
    connect(m_sunIntSlider, &QSlider::valueChanged, this, &MainWindow::onSunIntensityChanged);
    siRow->addWidget(m_sunIntSlider, 1); siRow->addWidget(m_sunIntLabel);
    sf->addRow("Sun Intensity:", siRow);

    m_csmTelemetryLabel = new QLabel("CSM 4-Cascade Splits: computing...", sunGroup);
    m_csmTelemetryLabel->setWordWrap(true);
    sf->addRow("Cascade Splits:", m_csmTelemetryLabel);
    wvbox->addWidget(sunGroup);

    auto* hdrGroup = new QGroupBox("HDR Framebuffer (RGBA16F) & Tonemapping", worldTab);
    auto* hf = new QFormLayout(hdrGroup);

    m_tonemapCombo = new QComboBox(hdrGroup);
    m_tonemapCombo->addItem("ACES Filmic (Recommended)", RMJ_TONEMAP_ACES_FILMIC);
    m_tonemapCombo->addItem("Reinhard", RMJ_TONEMAP_REINHARD);
    m_tonemapCombo->addItem("Linear Clamp (No Tonemap)", RMJ_TONEMAP_NONE);
    connect(m_tonemapCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onTonemapChanged);
    hf->addRow("Tonemapper:", m_tonemapCombo);

    auto* exRow = new QHBoxLayout();
    m_exposureSlider = new QSlider(Qt::Horizontal, hdrGroup);
    m_exposureSlider->setRange(20, 400);
    m_exposureSlider->setValue(100);
    m_exposureLabel = new QLabel("1.00 EV", hdrGroup);
    m_exposureLabel->setMinimumWidth(52);
    connect(m_exposureSlider, &QSlider::valueChanged, this, &MainWindow::onExposureChanged);
    exRow->addWidget(m_exposureSlider, 1); exRow->addWidget(m_exposureLabel);
    hf->addRow("Exposure:", exRow);

    m_hdrTelemetryLabel = new QLabel("HDR Lum: probing...", hdrGroup);
    m_hdrTelemetryLabel->setWordWrap(true);
    hf->addRow("HDR Stats:", m_hdrTelemetryLabel);
    wvbox->addWidget(hdrGroup);
    wvbox->addStretch(1);
    tabs->addTab(worldTab, "Lighting & HDR");

    /* TAB 3: Multi-Layer NPC Inspector */
    auto* npcTab = new QWidget(tabs);
    auto* nvbox = new QVBoxLayout(npcTab);
    m_npcTable = new QTableWidget(0, 7, npcTab);
    m_npcTable->setHorizontalHeaderLabels({"ID", "Name", "Faction", "LOD", "HP", "Alert", "Goal"});
    m_npcTable->horizontalHeader()->setStretchLastSection(true);
    m_npcTable->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_npcTable->setSelectionMode(QAbstractItemView::SingleSelection);
    m_npcTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    nvbox->addWidget(m_npcTable, 1);

    auto* npcBtnRow = new QHBoxLayout();
    auto* dmgBtn = new QPushButton("Headshot (2.5x)", npcTab);
    auto* ragBtn = new QPushButton("Ragdoll", npcTab);
    auto* sndBtn = new QPushButton("Sound Alert!", npcTab);
    connect(dmgBtn, &QPushButton::clicked, this, &MainWindow::onDamageSelectedNpc);
    connect(ragBtn, &QPushButton::clicked, this, &MainWindow::onRagdollSelectedNpc);
    connect(sndBtn, &QPushButton::clicked, this, &MainWindow::onBroadcastSound);
    npcBtnRow->addWidget(dmgBtn); npcBtnRow->addWidget(ragBtn); npcBtnRow->addWidget(sndBtn);
    nvbox->addLayout(npcBtnRow);
    tabs->addTab(npcTab, "NPCs");

    /* TAB 4: High-Fidelity Physics & Debug */
    auto* physTab = new QWidget(tabs);
    auto* pvbox = new QVBoxLayout(physTab);
    m_physStatsLabel = new QLabel("Bodies: 0", physTab);
    m_physStatsLabel->setWordWrap(true);
    pvbox->addWidget(m_physStatsLabel);

    auto* gravRow = new QHBoxLayout();
    m_gravLabel = new QLabel("Gravity Y: -9.81", physTab);
    m_gravSlider = new QSlider(Qt::Horizontal, physTab);
    m_gravSlider->setRange(-250, 50);
    m_gravSlider->setValue(-98);
    connect(m_gravSlider, &QSlider::valueChanged, this, &MainWindow::onGravityChanged);
    gravRow->addWidget(m_gravLabel); gravRow->addWidget(m_gravSlider, 1);
    pvbox->addLayout(gravRow);

    m_debugDrawCheck = new QCheckBox("Render Debug Nav / Perception Lines", physTab);
    m_debugDrawCheck->setChecked(true);
    connect(m_debugDrawCheck, &QCheckBox::toggled, this, &MainWindow::onDebugDrawToggled);
    pvbox->addWidget(m_debugDrawCheck);

    auto* pBtnRow = new QHBoxLayout();
    auto* crateBtn  = new QPushButton("Drop Crate", physTab);
    auto* sphereBtn = new QPushButton("Launch Sphere", physTab);
    auto* rayBtn    = new QPushButton("Camera Raycast", physTab);
    connect(crateBtn,  &QPushButton::clicked, this, &MainWindow::onDropCrate);
    connect(sphereBtn, &QPushButton::clicked, this, &MainWindow::onLaunchSphere);
    connect(rayBtn,    &QPushButton::clicked, this, &MainWindow::onCameraRaycast);
    pBtnRow->addWidget(crateBtn); pBtnRow->addWidget(sphereBtn); pBtnRow->addWidget(rayBtn);
    pvbox->addLayout(pBtnRow);

    m_rayResultLabel = new QLabel("Raycast: idle", physTab);
    pvbox->addWidget(m_rayResultLabel);
    pvbox->addStretch(1);
    tabs->addTab(physTab, "Physics");

    m_detailsDock->setWidget(tabs);
    addDockWidget(Qt::RightDockWidgetArea, m_detailsDock);
}

void MainWindow::setupProfilerConsoleDock() {
    m_profilerDock = new QDockWidget("PROFILER, MEMORY BUDGET & OUTPUT CONSOLE", this);
    m_profilerDock->setMaximumHeight(230);
    auto* root = new QWidget(m_profilerDock);
    auto* vbox = new QVBoxLayout(root);
    vbox->setSpacing(5);

    auto* topRow = new QHBoxLayout();
    topRow->addWidget(new QLabel("Frame Budget:", root));
    m_budgetBar = new QProgressBar(root);
    m_budgetBar->setRange(0, 100);
    m_budgetBar->setValue(10);
    m_budgetBar->setFormat("0.00 / 16.67 ms (0%)");
    m_budgetBar->setMinimumWidth(240);
    topRow->addWidget(m_budgetBar, 1);

    topRow->addWidget(new QLabel("Target (ms):", root));
    m_budgetSpin = new QDoubleSpinBox(root);
    m_budgetSpin->setRange(1.0, 200.0);
    m_budgetSpin->setSingleStep(1.0);
    m_budgetSpin->setValue(16.67);
    connect(m_budgetSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MainWindow::onBudgetChanged);
    topRow->addWidget(m_budgetSpin);

    auto* clrBtn = new QPushButton("Clear Log", root);
    connect(clrBtn, &QPushButton::clicked, this, [this]() { if (m_console) m_console->clear(); });
    topRow->addWidget(clrBtn);
    vbox->addLayout(topRow);

    m_profZonesLabel = new QLabel("Zones: idle", root);
    m_memoryStatsLabel = new QLabel("Memory: probing...", root);
    m_gpuCapsLabel = new QLabel("GPU: probing...", root);
    vbox->addWidget(m_profZonesLabel);
    vbox->addWidget(m_memoryStatsLabel);
    vbox->addWidget(m_gpuCapsLabel);

    m_console = new QPlainTextEdit(root);
    m_console->setReadOnly(true);
    vbox->addWidget(m_console, 1);

    m_profilerDock->setWidget(root);
    addDockWidget(Qt::BottomDockWidgetArea, m_profilerDock);
}

void MainWindow::logMessage(const QString& msg) {
    if (m_console) m_console->appendPlainText(msg);
}

void MainWindow::refreshAllPanels() {
    refreshOutliner();
    populateEntityInspector();
    populateMaterialInspector();
    refreshNpcTable();
    refreshPhysicsStats();
    refreshLightingAndHdrStats();
    refreshProfilerAndConsole();
}

void MainWindow::refreshOutliner() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;

    ScopedUiLock uiLock(m_uiUpdateDepth);
    const QSignalBlocker blockSelMat(m_selMatCombo);
    const QSignalBlocker blockSpawnMat(m_spawnMatCombo);
    const QSignalBlocker blockEntityList(m_entityList);

    int prevSelMat = m_selMatCombo->currentIndex();
    m_selMatCombo->clear();
    m_spawnMatCombo->clear();
    for (u32 i = 0; i < map->material_count; ++i) {
        const rmj_material& m = map->materials[i];
        QString label = QString("Mat %1 (rgb=%2,%3,%4 r=%5)")
                            .arg(i)
                            .arg(m.albedo.x, 0, 'f', 2)
                            .arg(m.albedo.y, 0, 'f', 2)
                            .arg(m.albedo.z, 0, 'f', 2)
                            .arg(m.roughness, 0, 'f', 2);
        m_selMatCombo->addItem(label, i);
        m_spawnMatCombo->addItem(label, i);
    }
    if (prevSelMat >= 0 && prevSelMat < m_selMatCombo->count()) {
        m_selMatCombo->setCurrentIndex(prevSelMat);
    }

    QString filter = m_outlinerFilter ? m_outlinerFilter->text().trimmed().toLower() : QString();
    m_entityList->clear();
    int selectListRow = -1;
    for (u32 i = 0; i < map->entity_count; ++i) {
        const rmj_map_entity& ent = map->entities[i];
        QString name = ent.name[0] ? QString::fromUtf8(ent.name) : QString("entity_%1").arg(i);
        if (!filter.isEmpty() && !name.toLower().contains(filter)) continue;

        auto* item = new QListWidgetItem(
            QString("#%1  %2  [%3]")
                .arg(ent.id)
                .arg(name)
                .arg(ent.is_static ? "Static" : "Dynamic")
        );
        item->setData(Qt::UserRole, (int)i);
        m_entityList->addItem(item);
        if ((int)i == m_selectedEntityIdx) selectListRow = m_entityList->count() - 1;
    }
    if (selectListRow >= 0) {
        m_entityList->setCurrentRow(selectListRow);
    }
}

void MainWindow::onOutlinerFilterChanged(const QString& text) {
    Q_UNUSED(text);
    refreshOutliner();
}

void MainWindow::populateEntityInspector() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    ScopedUiLock uiLock(m_uiUpdateDepth);
    if (!map || m_selectedEntityIdx < 0 || (u32)m_selectedEntityIdx >= map->entity_count) {
        m_selTitleLabel->setText("No Entity Selected");
        return;
    }
    const rmj_map_entity& ent = map->entities[m_selectedEntityIdx];
    m_selTitleLabel->setText(QString("Selected: #%1 %2").arg(ent.id).arg(ent.name[0] ? ent.name : "entity"));
    m_selPosX->setValue(ent.pos.x);
    m_selPosY->setValue(ent.pos.y);
    m_selPosZ->setValue(ent.pos.z);

    double yaw = 0, pitch = 0, roll = 0;
    quatToEulerDeg(ent.rot, yaw, pitch, roll);
    m_selRotYaw->setValue(yaw);
    m_selRotPitch->setValue(pitch);
    m_selRotRoll->setValue(roll);

    m_selScaleX->setValue(ent.scale.x);
    m_selScaleY->setValue(ent.scale.y);
    m_selScaleZ->setValue(ent.scale.z);
    m_selStaticCheck->setChecked(ent.is_static);
    if ((int)ent.material_id < m_selMatCombo->count()) {
        const QSignalBlocker blockMat(m_selMatCombo);
        m_selMatCombo->setCurrentIndex((int)ent.material_id);
    }
}

void MainWindow::updateMaterialSwatchStyle(rmj_vec3 albedo) {
    int r = RMJ_CLAMP((int)(albedo.x * 255.0f + 0.5f), 0, 255);
    int g = RMJ_CLAMP((int)(albedo.y * 255.0f + 0.5f), 0, 255);
    int b = RMJ_CLAMP((int)(albedo.z * 255.0f + 0.5f), 0, 255);
    QColor c(r, g, b);
    QColor fg = (c.lightness() > 135) ? QColor(18, 20, 24) : QColor(245, 248, 252);
    m_matColorBtn->setText(QString("RGB(%1, %2, %3)").arg(r).arg(g).arg(b));
    m_matColorBtn->setStyleSheet(
        QString("background-color: %1; color: %2; font-weight: 700; border: 1px solid #495770;")
            .arg(c.name()).arg(fg.name())
    );
}

void MainWindow::populateMaterialInspector() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || map->material_count == 0) return;

    u32 matId = 0;
    if (m_selectedEntityIdx >= 0 && (u32)m_selectedEntityIdx < map->entity_count) {
        matId = RMJ_MIN(map->entities[m_selectedEntityIdx].material_id, map->material_count - 1);
    }
    const rmj_material& m = map->materials[matId];
    ScopedUiLock uiLock(m_uiUpdateDepth);
    updateMaterialSwatchStyle(m.albedo);
    m_matRoughSlider->setValue(RMJ_CLAMP((int)std::round(m.roughness * 100.0f), 5, 100));
    m_matRoughLabel->setText(QString::number(m.roughness, 'f', 2));
    m_matMetalSlider->setValue(RMJ_CLAMP((int)std::round(m.metallic * 100.0f), 0, 100));
    m_matMetalLabel->setText(QString::number(m.metallic, 'f', 2));
    m_matEmitR->setValue(m.emission.x);
    m_matEmitG->setValue(m.emission.y);
    m_matEmitB->setValue(m.emission.z);
    m_matIorSpin->setValue(m.ior > 0.5f ? m.ior : 1.5f);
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
            .arg(ps.body_count).arg(ps.active_bodies).arg(ps.contact_count)
            .arg(ps.joint_count).arg(ps.substeps_last_step).arg(ps.step_time_ms, 0, 'f', 3)
    );
}

void MainWindow::refreshLightingAndHdrStats() {
    rmj_rhi* rhi = rmj_engine_get_rhi(m_engine);
    if (!rhi) return;
    const rmj_csm_data* csm = rmj_rhi_get_csm(rhi);
    if (csm && m_csmTelemetryLabel) {
        m_csmTelemetryLabel->setText(
            QString("Res %1² | Splits: [%2m, %3m, %4m, %5m]")
                .arg(csm->shadow_res)
                .arg(csm->split_depths[0], 0, 'f', 1)
                .arg(csm->split_depths[1], 0, 'f', 1)
                .arg(csm->split_depths[2], 0, 'f', 1)
                .arg(csm->split_depths[3], 0, 'f', 1)
        );
    }
    rmj_hdr_stats hs = rmj_rhi_get_hdr_stats(rhi);
    if (m_hdrTelemetryLabel) {
        m_hdrTelemetryLabel->setText(
            QString("Max Lum: %1 | Avg Lum: %2 | >1.0 Pixels: %3")
                .arg(hs.max_luminance, 0, 'f', 2)
                .arg(hs.avg_luminance, 0, 'f', 3)
                .arg(hs.hdr_pixels_above_1)
        );
    }
}

void MainWindow::refreshProfilerAndConsole() {
    rmj_engine_stats st = rmj_engine_get_stats(m_engine);

    double budget = st.profiler.budget_ms > 0.01 ? st.profiler.budget_ms : 16.67;
    int pct = RMJ_CLAMP((int)std::round((st.profiler.frame_ms / budget) * 100.0), 0, 100);
    m_budgetBar->setValue(pct);
    m_budgetBar->setFormat(
        QString("%1 / %2 ms (%3%4)")
            .arg(st.profiler.frame_ms, 0, 'f', 2)
            .arg(budget, 0, 'f', 2)
            .arg(pct)
            .arg(st.profiler.over_budget ? "% OVER" : "%")
    );
    QString barCol = st.profiler.over_budget ? "#ef4444" : (pct > 80 ? "#f59e0b" : "#10b981");
    m_budgetBar->setStyleSheet(QString("QProgressBar::chunk { background-color: %1; }").arg(barCol));

    QString zones;
    for (u32 i = 0; i < st.profiler.zone_count && i < 6; ++i) {
        if (!zones.isEmpty()) zones += "  |  ";
        zones += QString("%1: %2ms (peak %3)")
                     .arg(QString::fromUtf8(st.profiler.zones[i].name))
                     .arg(st.profiler.zones[i].last_ms, 0, 'f', 2)
                     .arg(st.profiler.zones[i].peak_ms, 0, 'f', 2);
    }
    m_profZonesLabel->setText("Profiler Zones: " + (zones.isEmpty() ? "idle" : zones));

    double liveMb = (double)st.memory.total_live_bytes / (1024.0 * 1024.0);
    double peakMb = (double)st.memory.total_peak_bytes / (1024.0 * 1024.0);
    double vkKb   = (double)st.memory.by_tag[RMJ_MEM_VULKAN].live_bytes / 1024.0;
    double rhiKb  = (double)st.memory.by_tag[RMJ_MEM_RENDER].live_bytes / 1024.0;
    double wldKb  = (double)st.memory.by_tag[RMJ_MEM_WORLD].live_bytes / 1024.0;
    m_memoryStatsLabel->setText(
        QString("Tagged Heap: %1 MB live (Peak %2 MB)  |  Vulkan: %3 KB  |  Render: %4 KB  |  World: %5 KB")
            .arg(liveMb, 0, 'f', 2).arg(peakMb, 0, 'f', 2)
            .arg(vkKb, 0, 'f', 1).arg(rhiKb, 0, 'f', 1).arg(wldKb, 0, 'f', 1)
    );

    m_gpuCapsLabel->setText(
        QString("GPU: %1 (Vulkan %2.%3 | AS:%4 RT:%5 RayQuery:%6)  |  Culling: %7/%8 visible (Frustum:-%9 Hi-Z:-%10)")
            .arg(QString::fromUtf8(st.gpu.device_name))
            .arg(st.gpu.api_version_major).arg(st.gpu.api_version_minor)
            .arg(st.gpu.supports_acceleration_structure ? "Y" : "N")
            .arg(st.gpu.supports_ray_tracing_pipeline ? "Y" : "N")
            .arg(st.gpu.supports_ray_query ? "Y" : "N")
            .arg(st.cull.visible_instances).arg(st.cull.total_instances)
            .arg(st.cull.frustum_culled).arg(st.cull.occlusion_culled)
    );
}

void MainWindow::onFrameStepped() {
    m_uiRefreshCounter++;
    /* Keep toolbar render mode combo synced if keyboard shortcuts 1/2/3 were pressed */
    rmj_render_mode mode = rmj_rhi_get_mode(rmj_engine_get_rhi(m_engine));
    if (m_modeCombo && m_modeCombo->currentIndex() != (int)mode) {
        m_modeCombo->blockSignals(true);
        m_modeCombo->setCurrentIndex((int)mode);
        m_modeCombo->blockSignals(false);
    }
    if ((m_uiRefreshCounter % 10) == 0) {
        refreshNpcTable();
        refreshPhysicsStats();
        refreshProfilerAndConsole();
        /* If physics is actively running and we're inspecting a dynamic entity, update XYZ live */
        if (!rmj_engine_is_paused(m_engine) && m_selectedEntityIdx >= 0) {
            populateEntityInspector();
        }
    }
    if ((m_uiRefreshCounter % 30) == 0) {
        refreshLightingAndHdrStats();
    }
}

void MainWindow::onGizmoModeSelected(ViewportWidget::GizmoMode mode) {
    m_viewport->setGizmoMode(mode);
    m_toolSelectBtn->setChecked(mode == ViewportWidget::GizmoMode::Select);
    m_toolMoveBtn->setChecked(mode == ViewportWidget::GizmoMode::Move);
    m_toolScaleBtn->setChecked(mode == ViewportWidget::GizmoMode::Scale);
}

void MainWindow::onGridSnapToggled(bool checked) {
    m_viewport->setGridSnap(checked, 0.25f);
    logMessage(checked ? "Grid snap enabled (0.25m)" : "Grid snap disabled");
}

void MainWindow::onPieToggled(bool checked) {
    togglePiePlay(checked);
}

void MainWindow::togglePiePlay(bool play) {
    if (play && !m_pieSnapshot) {
        rmj_map* cur = rmj_engine_get_map(m_engine);
        m_pieSnapshot = rmj_map_clone(cur);
        rmj_engine_get_camera(m_engine, &m_pieSavedCamPos, &m_pieSavedCamYaw, &m_pieSavedCamPitch);

        rmj_engine_set_paused(m_engine, false);
        m_playPauseBtn->blockSignals(true);
        m_playPauseBtn->setChecked(false);
        m_playPauseBtn->setText("Pause Sim");
        m_playPauseBtn->blockSignals(false);

        m_pieBtn->blockSignals(true);
        m_pieBtn->setChecked(true);
        m_pieBtn->setText("■ Stop (PIE)");
        m_pieBtn->blockSignals(false);

        m_viewport->setPieActive(true);
        statusBar()->showMessage("PIE RUNNING — Physics & Multi-Layer NPC AI live! Click ■ Stop (PIE) to roll back.");
        logMessage("Started Play-In-Editor (PIE) session (map snapshot stored).");
    } else if (!play && m_pieSnapshot) {
        rmj_engine_set_paused(m_engine, true);
        rmj_engine_reload_world(m_engine, m_pieSnapshot);
        m_pieSnapshot = nullptr; /* ownership transferred to engine */
        rmj_engine_set_camera(m_engine, m_pieSavedCamPos, m_pieSavedCamYaw, m_pieSavedCamPitch);

        m_playPauseBtn->blockSignals(true);
        m_playPauseBtn->setChecked(true);
        m_playPauseBtn->setText("Resume Sim");
        m_playPauseBtn->blockSignals(false);

        m_pieBtn->blockSignals(true);
        m_pieBtn->setChecked(false);
        m_pieBtn->setText("▶ Play (PIE)");
        m_pieBtn->blockSignals(false);

        m_viewport->setPieActive(false);
        refreshAllPanels();
        statusBar()->showMessage("Stopped PIE — World cleanly rolled back to pre-play snapshot.");
        logMessage("Stopped PIE — rolled back world & NPCs cleanly.");
    }
}

void MainWindow::onNewMap() {
    if (isPieActive()) togglePiePlay(false);
    rmj_map* fresh = rmj_map_create("new_map");
    rmj_material m0{}; m0.albedo = {0.55f, 0.58f, 0.62f}; m0.roughness = 0.8f; m0.ior = 1.5f;
    rmj_material m1{}; m1.albedo = {0.85f, 0.22f, 0.18f}; m1.roughness = 0.35f; m1.ior = 1.5f;
    rmj_material m2{}; m2.albedo = {0.16f, 0.72f, 0.70f}; m2.roughness = 0.3f; m2.ior = 1.5f;
    rmj_material m3{}; m3.albedo = {0.92f, 0.94f, 0.96f}; m3.roughness = 0.08f; m3.metallic = 0.95f; m3.ior = 1.5f;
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

    m_undoStack->clear();
    m_selectedEntityIdx = 0;
    m_viewport->setSelectedEntityIndex(0);
    rmj_engine_reload_world(m_engine, fresh);
    refreshAllPanels();
    logMessage("Created new empty map.");
}

void MainWindow::onOpenMap() {
    if (isPieActive()) togglePiePlay(false);
    QString path = QFileDialog::getOpenFileName(this, "Open Ramanuj Map", QString(), "Ramanuj Map (*.rmjmap);;All Files (*)");
    if (path.isEmpty()) return;
    rmj_map* m = rmj_map_load(path.toUtf8().constData());
    if (!m) {
        QMessageBox::warning(this, "Open Failed", "Could not load .rmjmap file.");
        return;
    }
    m_undoStack->clear();
    m_selectedEntityIdx = (m->entity_count > 0) ? 0 : -1;
    m_viewport->setSelectedEntityIndex(m_selectedEntityIdx);
    rmj_engine_reload_world(m_engine, m);
    refreshAllPanels();
    logMessage(QString("Loaded map: %1").arg(path));
}

void MainWindow::onSaveMap() {
    QString path = QFileDialog::getSaveFileName(this, "Save Ramanuj Map", "level.rmjmap", "Ramanuj Map (*.rmjmap)");
    if (path.isEmpty()) return;
    rmj_map* m = isPieActive() ? m_pieSnapshot : rmj_engine_get_map(m_engine);
    if (rmj_map_save(m, path.toUtf8().constData())) {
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
    if (isPieActive()) togglePiePlay(false);
    m_undoStack->clear();
    rmj_engine_reload_world(m_engine, rmj_map_build_default_demo());
    m_selectedEntityIdx = 1;
    m_viewport->setSelectedEntityIndex(1);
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
    populateEntityInspector();
}

void MainWindow::onReloadShaders() {
    bool ok = rmj_engine_reload_shaders(m_engine);
    logMessage(ok ? "Hot-reloaded shaders/raster.frag cleanly." : "Shader hot-reload failed.");
}

void MainWindow::onBudgetChanged(double ms) {
    rmj_engine_set_frame_budget_ms(m_engine, ms);
}

void MainWindow::onTimeOfDayChanged(int value) {
    f32 hr = (f32)value / 10.0f;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (map) map->time_of_day_hours = hr;

    int hh = (int)hr;
    int mm = (int)((hr - hh) * 60.0f);
    m_todLabel->setText(QString("%1:%2").arg(hh, 2, 10, QChar('0')).arg(mm, 2, 10, QChar('0')));

    /* Map 06:00..18:00 to sun arc across the sky; night gets cool low-intensity moonlight */
    float angle = ((hr - 6.0f) / 12.0f) * RMJ_PI;
    float sunSin = std::sin(angle);
    float sunCos = std::cos(angle);
    rmj_vec3 dir = rmj_v3_norm(rmj_v3(sunCos * 0.85f, RMJ_MAX(sunSin, 0.12f), 0.38f));

    rmj_vec3 col;
    float baseMult = 1.0f;
    if (sunSin > 0.0f) {
        float warm = 1.0f - RMJ_CLAMP(sunSin * 1.4f, 0.0f, 1.0f);
        col = rmj_v3(1.0f, 0.96f - warm * 0.35f, 0.92f - warm * 0.60f);
        baseMult = 0.4f + 0.6f * sunSin;
    } else {
        dir = rmj_v3_norm(rmj_v3(-0.3f, 0.6f, 0.4f));
        col = rmj_v3(0.45f, 0.62f, 1.0f);
        baseMult = 0.22f;
    }
    float uiInt = m_sunIntSlider ? (float)m_sunIntSlider->value() / 10.0f : 3.2f;
    rmj_rhi_set_sun(rmj_engine_get_rhi(m_engine), dir, col, uiInt * baseMult);
}

void MainWindow::onSunIntensityChanged(int value) {
    m_sunIntLabel->setText(QString::number((float)value / 10.0f, 'f', 1));
    onTimeOfDayChanged(m_todSlider->value());
}

void MainWindow::onTonemapChanged(int idx) {
    rmj_tonemap_op op = (rmj_tonemap_op)m_tonemapCombo->itemData(idx).toInt();
    float exp = (float)m_exposureSlider->value() / 100.0f;
    rmj_rhi_set_tonemap(rmj_engine_get_rhi(m_engine), op, exp);
    logMessage(QString("Tonemapper set to %1").arg(m_tonemapCombo->currentText()));
}

void MainWindow::onExposureChanged(int value) {
    float exp = (float)value / 100.0f;
    m_exposureLabel->setText(QString("%1 EV").arg(exp, 0, 'f', 2));
    rmj_tonemap_op op = (rmj_tonemap_op)m_tonemapCombo->currentData().toInt();
    rmj_rhi_set_tonemap(rmj_engine_get_rhi(m_engine), op, exp);
}

void MainWindow::onEntitySelected(int row) {
    if (m_uiUpdateDepth > 0) return;
    if (row < 0) {
        m_selectedEntityIdx = -1;
        m_viewport->setSelectedEntityIndex(-1);
        populateEntityInspector();
        return;
    }
    QListWidgetItem* item = m_entityList->item(row);
    int realIdx = item ? item->data(Qt::UserRole).toInt() : row;
    m_selectedEntityIdx = realIdx;
    m_viewport->setSelectedEntityIndex(realIdx);
    populateEntityInspector();
    populateMaterialInspector();
}

void MainWindow::onViewportEntityPicked(int entityIdx) {
    m_selectedEntityIdx = entityIdx;
    {
        ScopedUiLock uiLock(m_uiUpdateDepth);
        const QSignalBlocker blockList(m_entityList);
        for (int r = 0; r < m_entityList->count(); ++r) {
            if (m_entityList->item(r)->data(Qt::UserRole).toInt() == entityIdx) {
                m_entityList->setCurrentRow(r);
                break;
            }
        }
        if (entityIdx < 0) m_entityList->clearSelection();
    }
    populateEntityInspector();
    populateMaterialInspector();
}

void MainWindow::onViewportGizmoDragging(int entityIdx) {
    if (entityIdx == m_selectedEntityIdx) {
        populateEntityInspector();
    }
}

void MainWindow::onViewportTransformCommitted(int entityIdx, EntityTransformSnapshot before, EntityTransformSnapshot after) {
    if (entityIdx < 0) return;
    m_undoStack->push(new CmdTransformEntity(
        m_engine, (u32)entityIdx, before, after,
        [this]() {
            populateEntityInspector();
            refreshOutliner();
        },
        "Gizmo Transform"
    ));
}

void MainWindow::onApplyEntityInspector() {
    if (m_uiUpdateDepth > 0) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || m_selectedEntityIdx < 0 || (u32)m_selectedEntityIdx >= map->entity_count) return;

    const rmj_map_entity& cur = map->entities[m_selectedEntityIdx];
    EntityTransformSnapshot before = {cur.pos, cur.rot, cur.scale, cur.material_id, cur.is_static};
    EntityTransformSnapshot after = {
        rmj_v3((f32)m_selPosX->value(), (f32)m_selPosY->value(), (f32)m_selPosZ->value()),
        eulerDegToQuat(m_selRotYaw->value(), m_selRotPitch->value(), m_selRotRoll->value()),
        rmj_v3((f32)m_selScaleX->value(), (f32)m_selScaleY->value(), (f32)m_selScaleZ->value()),
        (u32)m_selMatCombo->currentData().toUInt(),
        m_selStaticCheck->isChecked()
    };

    m_undoStack->push(new CmdTransformEntity(
        m_engine, (u32)m_selectedEntityIdx, before, after,
        [this]() {
            if (m_uiUpdateDepth == 0) populateEntityInspector();
            refreshOutliner();
        },
        "Edit Entity"
    ));
}

void MainWindow::onPickMaterialColor() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || map->material_count == 0) return;
    u32 matId = (m_selectedEntityIdx >= 0 && (u32)m_selectedEntityIdx < map->entity_count)
        ? RMJ_MIN(map->entities[m_selectedEntityIdx].material_id, map->material_count - 1)
        : 0;
    const rmj_material before = map->materials[matId];
    QColor init(
        RMJ_CLAMP((int)(before.albedo.x * 255.0f), 0, 255),
        RMJ_CLAMP((int)(before.albedo.y * 255.0f), 0, 255),
        RMJ_CLAMP((int)(before.albedo.z * 255.0f), 0, 255)
    );
    QColor picked = QColorDialog::getColor(init, this, "Select PBR Base Albedo");
    if (!picked.isValid()) return;

    rmj_material after = before;
    after.albedo = rmj_v3((f32)picked.redF(), (f32)picked.greenF(), (f32)picked.blueF());
    m_undoStack->push(new CmdEditMaterial(
        m_engine, matId, before, after,
        [this]() {
            populateMaterialInspector();
            refreshOutliner();
        }
    ));
}

void MainWindow::onApplyMaterialEdits() {
    if (m_uiUpdateDepth > 0) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || map->material_count == 0) return;

    u32 matId = (m_selectedEntityIdx >= 0 && (u32)m_selectedEntityIdx < map->entity_count)
        ? RMJ_MIN(map->entities[m_selectedEntityIdx].material_id, map->material_count - 1)
        : 0;
    const rmj_material before = map->materials[matId];
    rmj_material after = before;
    after.roughness = (f32)m_matRoughSlider->value() / 100.0f;
    after.metallic  = (f32)m_matMetalSlider->value() / 100.0f;
    after.emission  = rmj_v3((f32)m_matEmitR->value(), (f32)m_matEmitG->value(), (f32)m_matEmitB->value());
    after.ior       = (f32)m_matIorSpin->value();

    m_matRoughLabel->setText(QString::number(after.roughness, 'f', 2));
    m_matMetalLabel->setText(QString::number(after.metallic, 'f', 2));

    m_undoStack->push(new CmdEditMaterial(
        m_engine, matId, before, after,
        [this]() {
            if (m_uiUpdateDepth == 0) populateMaterialInspector();
            refreshOutliner();
        }
    ));
}

void MainWindow::onSpawnAtCamera(int meshKind) {
    rmj_vec3 cam{};
    f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
    rmj_vec3 fwd = rmj_v3_norm(rmj_v3(
        -std::sin(yaw) * std::cos(pitch),
        std::sin(pitch),
        -std::cos(yaw) * std::cos(pitch)
    ));
    rmj_vec3 pos = rmj_v3_add(cam, rmj_v3_scale(fwd, 4.0f));
    m_spawnX->setValue(pos.x);
    m_spawnY->setValue(pos.y);
    m_spawnZ->setValue(pos.z);
    for (int i = 0; i < m_spawnMeshCombo->count(); ++i) {
        if (m_spawnMeshCombo->itemData(i).toInt() == meshKind) {
            m_spawnMeshCombo->setCurrentIndex(i);
            break;
        }
    }
    onSpawnEntity();
}

void MainWindow::onSpawnEntity() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;

    rmj_map_entity ent{};
    std::snprintf(ent.name, sizeof(ent.name), "prop_%u", map->entity_count + 1);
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

    m_undoStack->push(new CmdAddEntity(m_engine, ent, [this](int idx) {
        m_selectedEntityIdx = idx;
        m_viewport->setSelectedEntityIndex(idx);
        refreshOutliner();
        populateEntityInspector();
        populateMaterialInspector();
    }));
    logMessage(QString("Spawned '%1' at (%2, %3, %4)").arg(ent.name).arg(ent.pos.x, 0, 'f', 1).arg(ent.pos.y, 0, 'f', 1).arg(ent.pos.z, 0, 'f', 1));
}

void MainWindow::onDuplicateSelected() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || m_selectedEntityIdx < 0 || (u32)m_selectedEntityIdx >= map->entity_count) return;
    rmj_map_entity dup = map->entities[m_selectedEntityIdx];
    dup.physics_body_id = 0;
    std::snprintf(dup.name, sizeof(dup.name), "dup_%u", map->entity_count + 1);
    dup.pos.x += 1.25f;

    m_undoStack->push(new CmdAddEntity(m_engine, dup, [this](int idx) {
        m_selectedEntityIdx = idx;
        m_viewport->setSelectedEntityIndex(idx);
        refreshOutliner();
        populateEntityInspector();
        populateMaterialInspector();
    }, "Duplicate Entity"));
    logMessage("Duplicated selected entity (+1.25m X).");
}

void MainWindow::onDeleteSelected() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || m_selectedEntityIdx < 0 || (u32)m_selectedEntityIdx >= map->entity_count) return;
    /* Keep ground floor safely if it's entity 0 unless explicitly empty desired; still allow Undo! */
    u32 idx = (u32)m_selectedEntityIdx;
    QString nm = QString::fromUtf8(map->entities[idx].name);
    m_undoStack->push(new CmdDeleteEntity(m_engine, idx, [this](int nextSel) {
        m_selectedEntityIdx = nextSel;
        m_viewport->setSelectedEntityIndex(nextSel);
        refreshOutliner();
        populateEntityInspector();
        populateMaterialInspector();
    }));
    logMessage(QString("Deleted entity '%1' (Ctrl+Z to Undo).").arg(nm));
}

void MainWindow::onFocusSelected() {
    m_viewport->focusOnEntity(m_selectedEntityIdx);
}

void MainWindow::onSpawnLight() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;
    rmj_vec3 pos = rmj_v3((f32)m_spawnX->value(), (f32)m_spawnY->value(), (f32)m_spawnZ->value());
    rmj_pt_light lgt{pos, 0.7f, {1.0f, 0.85f, 0.65f}, 36.0f};
    rmj_map_add_light(map, &lgt);
    rmj_engine_mark_scene_dirty(m_engine);
    logMessage(QString("Added HDR Point Light #%1 at (%2,%3,%4)").arg(map->light_count).arg(pos.x,0,'f',1).arg(pos.y,0,'f',1).arg(pos.z,0,'f',1));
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
                   .arg(npc->name).arg(lethal ? "LETHAL RAGDOLL" : "WOUNDED"));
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

void MainWindow::onDebugDrawToggled(bool checked) {
    rmj_engine_set_debug_draw(m_engine, checked);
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
    if (map && map->entity_count > 0) {
        rmj_map_entity* stored = &map->entities[map->entity_count - 1];
        rmj_rigid_body* rb = rmj_physics_get_body(rmj_engine_get_physics(m_engine), stored->physics_body_id);
        if (rb) rb->vel = rmj_v3_scale(fwd, 16.0f);
    }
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
                                      .arg(hit.body_id).arg(hit.distance, 0, 'f', 2)
                                      .arg(hit.point.x, 0, 'f', 1).arg(hit.point.y, 0, 'f', 1).arg(hit.point.z, 0, 'f', 1));
    } else {
        m_rayResultLabel->setText("Raycast: no hit");
    }
}

void MainWindow::onShowAbout() {
    QDialog dlg(this);
    dlg.setWindowTitle("About Ramanuj Engine");
    dlg.setMinimumWidth(480);

    auto* vbox = new QVBoxLayout(&dlg);
    vbox->setSpacing(10);

    QPixmap logo = rmj_ui::loadFullLogoPixmap();
    if (!logo.isNull()) {
        auto* banner = new QLabel(&dlg);
        banner->setAlignment(Qt::AlignCenter);
        banner->setPixmap(logo.scaled(440, 250, Qt::KeepAspectRatio, Qt::SmoothTransformation));
        banner->setStyleSheet("background-color: #11161c; border: 1px solid #2b3444; border-radius: 6px; padding: 6px;");
        vbox->addWidget(banner);
    }

    rmj_engine_stats st = rmj_engine_get_stats(m_engine);
    auto* info = new QLabel(
        QString(
            "<h3 style='margin:4px 0; color:#e2e8f0;'>Ramanuj Engine — Pro Studio Designer</h3>"
            "<p style='color:#94a3b8; margin:2px 0;'>Native Linux C11 Core + Qt6 Studio Editor &nbsp;|&nbsp; Pure GNU Make &amp; GCC</p>"
            "<hr style='border:1px solid #2a3240;'/>"
            "<p style='color:#cbd5e1; margin:4px 0;'><b>Active GPU:</b> %1 (Vulkan %2.%3)<br/>"
            "<b>Capabilities:</b> HDR RGBA16F + ACES Filmic, 4-Cascade CSM PCF, Hi-Z + Frustum Culling, "
            "Clustered Forward GGX PBR, SAH-BVH / HW RT (%4 / %5)</p>"
            "<p style='color:#94a3b8; margin:4px 0;'><b>Shortcuts:</b> Left-Click Pick &nbsp;|&nbsp; Q/W/E Gizmos &nbsp;|&nbsp; "
            "F Focus &nbsp;|&nbsp; Ctrl+D Duplicate &nbsp;|&nbsp; Del Delete &nbsp;|&nbsp; Ctrl+Z/Y Undo/Redo &nbsp;|&nbsp; "
            "Ctrl+R Reload Shaders &nbsp;|&nbsp; WASD/RMB Fly</p>"
        )
            .arg(QString::fromUtf8(st.gpu.device_name))
            .arg(st.gpu.api_version_major)
            .arg(st.gpu.api_version_minor)
            .arg(st.gpu.supports_ray_tracing_pipeline ? "RT: Yes" : "RT: SW")
            .arg(st.gpu.supports_ray_query ? "RayQuery: Yes" : "RayQuery: No"),
        &dlg
    );
    info->setWordWrap(true);
    vbox->addWidget(info);

    auto* okBtn = new QPushButton("Close", &dlg);
    connect(okBtn, &QPushButton::clicked, &dlg, &QDialog::accept);
    vbox->addWidget(okBtn, 0, Qt::AlignRight);

    dlg.exec();
}
