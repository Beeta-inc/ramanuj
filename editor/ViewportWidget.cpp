#include "ViewportWidget.hpp"
#include "StudioIcons.hpp"
#include "ParticleFxPanel.hpp"

#include <QDragEnterEvent>
#include <QDropEvent>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QMimeData>
#include <QMouseEvent>
#include <QPainter>
#include <QResizeEvent>
#include <QSignalBlocker>
#include <QUrl>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

ViewportWidget::ViewportWidget(rmj_engine* engine, QWidget* parent)
    : QWidget(parent), m_engine(engine) {
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setAcceptDrops(true);
    setMinimumSize(460, 300);

    std::memset(&m_input, 0, sizeof(m_input));
    std::memset(&m_lastRayHit, 0, sizeof(m_lastRayHit));

    setupOverlayToolbar();

    connect(&m_timer, &QTimer::timeout, this, &ViewportWidget::onTick);
    m_timer.setSingleShot(true);
    m_timer.start(16);
}

void ViewportWidget::setupOverlayToolbar() {
    m_overlayBar = new QFrame(this);
    m_overlayBar->setObjectName("vpToolbar");
    auto* hb = new QHBoxLayout(m_overlayBar);
    hb->setContentsMargins(0, 0, 0, 0);
    hb->setSpacing(8);

    auto makePill = [this](QHBoxLayout** outLay) {
        auto* pill = new QFrame(m_overlayBar);
        pill->setObjectName("vpPill");
        auto* l = new QHBoxLayout(pill);
        l->setContentsMargins(5, 2, 5, 2);
        l->setSpacing(3);
        if (outLay) *outLay = l;
        return pill;
    };
    auto addSep = [](QWidget* parent, QHBoxLayout* l) {
        auto* sep = new QFrame(parent);
        sep->setObjectName("vpDivider");
        l->addWidget(sep);
    };

    /* Pill 1: Camera Preset & Shading Modes */
    QHBoxLayout* p1Lay = nullptr;
    QFrame* pill1 = makePill(&p1Lay);

    m_vpViewCombo = new QComboBox(pill1);
    m_vpViewCombo->addItem("Perspective", (int)ViewPreset::Perspective);
    m_vpViewCombo->addItem("Top (-Y)",    (int)ViewPreset::Top);
    m_vpViewCombo->addItem("Front (-Z)",  (int)ViewPreset::Front);
    m_vpViewCombo->addItem("Side (-X)",   (int)ViewPreset::Side);
    m_vpViewCombo->setToolTip("Viewport Camera Angle");
    connect(m_vpViewCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
        setViewPreset((ViewPreset)m_vpViewCombo->itemData(i).toInt());
    });
    p1Lay->addWidget(m_vpViewCombo);

    m_vpShadingCombo = new QComboBox(pill1);
    m_vpShadingCombo->addItem("Lit (PBR)",     (int)ShadingMode::Lit);
    m_vpShadingCombo->addItem("Wireframe",     (int)ShadingMode::Wireframe);
    m_vpShadingCombo->addItem("Raytrace BVH",  (int)ShadingMode::Raytrace);
    m_vpShadingCombo->addItem("Path Trace GI", (int)ShadingMode::PathTrace);
    m_vpShadingCombo->addItem("Geo: Clay",     (int)ShadingMode::Clay);
    m_vpShadingCombo->addItem("Geo: Normals",  (int)ShadingMode::Normals);
    m_vpShadingCombo->addItem("Geo: Slope",    (int)ShadingMode::Slope);
    m_vpShadingCombo->addItem("Geo: Curvature",(int)ShadingMode::Curvature);
    m_vpShadingCombo->setToolTip("Viewport Shading & Geometry Inspection Mode");
    connect(m_vpShadingCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
        ShadingMode sm = (ShadingMode)m_vpShadingCombo->itemData(i).toInt();
        setShadingMode(sm);
        emit shadingModeRequested(sm);
    });
    p1Lay->addWidget(m_vpShadingCombo);

    addSep(pill1, p1Lay);

    m_vpGridBtn = new QPushButton("Grid", pill1);
    m_vpGridBtn->setObjectName("vpToggle");
    m_vpGridBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Grid));
    m_vpGridBtn->setIconSize(QSize(13, 13));
    m_vpGridBtn->setCheckable(true);
    m_vpGridBtn->setChecked(false);
    m_vpGridBtn->setToolTip("Toggle 1m / 5m 3D Reference Grid");
    connect(m_vpGridBtn, &QPushButton::toggled, this, &ViewportWidget::setShowGrid);
    p1Lay->addWidget(m_vpGridBtn);

    m_vpBoundsBtn = new QPushButton("Bounds", pill1);
    m_vpBoundsBtn->setObjectName("vpToggle");
    m_vpBoundsBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Bounds));
    m_vpBoundsBtn->setIconSize(QSize(13, 13));
    m_vpBoundsBtn->setCheckable(true);
    m_vpBoundsBtn->setChecked(false);
    m_vpBoundsBtn->setToolTip("Show 3D Wireframe Bounds & Colliders");
    connect(m_vpBoundsBtn, &QPushButton::toggled, this, &ViewportWidget::setShowBounds);
    p1Lay->addWidget(m_vpBoundsBtn);
    hb->addWidget(pill1);

    hb->addStretch(1);

    /* Pill 2: Transform Gizmos & Coordinate Space */
    QHBoxLayout* p2Lay = nullptr;
    QFrame* pill2 = makePill(&p2Lay);

    auto makeToolBtn = [this, pill2](rmj_ui::StudioIcon ic, const char* tip, GizmoMode gm) {
        auto* b = new QPushButton(pill2);
        b->setObjectName("segBtn");
        b->setIcon(rmj_ui::makeStudioIcon(ic));
        b->setIconSize(QSize(14, 14));
        b->setFixedSize(25, 22);
        b->setCheckable(true);
        b->setToolTip(tip);
        connect(b, &QPushButton::clicked, this, [this, gm]() {
            setGizmoMode(gm);
            emit gizmoModeRequested(gm);
        });
        return b;
    };

    m_vpSelectBtn = makeToolBtn(rmj_ui::StudioIcon::Select, "Select Actor (Q)", GizmoMode::Select);
    m_vpMoveBtn   = makeToolBtn(rmj_ui::StudioIcon::Move,   "Translate Gizmo (W)", GizmoMode::Move);
    m_vpRotateBtn = makeToolBtn(rmj_ui::StudioIcon::Rotate, "Rotate Gizmo (E)", GizmoMode::Rotate);
    m_vpScaleBtn  = makeToolBtn(rmj_ui::StudioIcon::Scale,  "Scale Gizmo (R)", GizmoMode::Scale);
    p2Lay->addWidget(m_vpSelectBtn);
    p2Lay->addWidget(m_vpMoveBtn);
    p2Lay->addWidget(m_vpRotateBtn);
    p2Lay->addWidget(m_vpScaleBtn);

    addSep(pill2, p2Lay);

    m_vpSpaceBtn = new QPushButton("World", pill2);
    m_vpSpaceBtn->setObjectName("vpToggle");
    m_vpSpaceBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::WorldSpace));
    m_vpSpaceBtn->setIconSize(QSize(13, 13));
    m_vpSpaceBtn->setCheckable(true);
    m_vpSpaceBtn->setToolTip("Toggle World / Local Transform Space (G)");
    connect(m_vpSpaceBtn, &QPushButton::clicked, this, [this](bool local) {
        setGizmoSpace(local ? GizmoSpace::Local : GizmoSpace::World);
        emit gizmoSpaceChanged(m_gizmoSpace);
    });
    p2Lay->addWidget(m_vpSpaceBtn);
    hb->addWidget(pill2);

    /* Pill 3: Snapping & Camera Speed */
    QHBoxLayout* p3Lay = nullptr;
    QFrame* pill3 = makePill(&p3Lay);

    m_vpSnapBtn = new QPushButton("Snap", pill3);
    m_vpSnapBtn->setObjectName("vpToggle");
    m_vpSnapBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Snap));
    m_vpSnapBtn->setIconSize(QSize(13, 13));
    m_vpSnapBtn->setCheckable(true);
    m_vpSnapBtn->setToolTip("Toggle Grid & Angle Snap");
    connect(m_vpSnapBtn, &QPushButton::toggled, this, [this](bool on) {
        setGridSnap(on, m_snapMoveStep, m_snapRotStepDeg, m_snapScaleStep);
        emit gridSnapToggled(on);
    });
    p3Lay->addWidget(m_vpSnapBtn);

    m_vpSnapStepCombo = new QComboBox(pill3);
    m_vpSnapStepCombo->addItem("0.1m",  0.10f);
    m_vpSnapStepCombo->addItem("0.25m", 0.25f);
    m_vpSnapStepCombo->addItem("0.5m",  0.50f);
    m_vpSnapStepCombo->addItem("1.0m",  1.00f);
    m_vpSnapStepCombo->setCurrentIndex(1);
    m_vpSnapStepCombo->setToolTip("Grid Snap Increment");
    connect(m_vpSnapStepCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
        m_snapMoveStep = m_vpSnapStepCombo->itemData(i).toFloat();
        m_snapScaleStep = m_snapMoveStep;
    });
    p3Lay->addWidget(m_vpSnapStepCombo);

    m_vpSpeedCombo = new QComboBox(pill3);
    m_vpSpeedCombo->addItem("0.5x", 0.5f);
    m_vpSpeedCombo->addItem("1x",   1.0f);
    m_vpSpeedCombo->addItem("2x",   2.0f);
    m_vpSpeedCombo->addItem("4x",   4.0f);
    m_vpSpeedCombo->setCurrentIndex(1);
    m_vpSpeedCombo->setToolTip("Camera Fly & Zoom Speed");
    connect(m_vpSpeedCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
        m_camSpeedMult = m_vpSpeedCombo->itemData(i).toFloat();
    });
    p3Lay->addWidget(m_vpSpeedCombo);

    addSep(pill3, p3Lay);

    auto* camResetBtn = new QPushButton(pill3);
    camResetBtn->setObjectName("segBtn");
    camResetBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::CamReset));
    camResetBtn->setIconSize(QSize(14, 14));
    camResetBtn->setFixedSize(25, 22);
    camResetBtn->setToolTip("Reset Camera to Default Perspective");
    connect(camResetBtn, &QPushButton::clicked, this, &ViewportWidget::resetCamera);
    p3Lay->addWidget(camResetBtn);
    hb->addWidget(pill3);

    /* Interactive Quick-Action Bar for Empty Zero-Project Canvas */
    m_emptyActionsBar = new QFrame(this);
    m_emptyActionsBar->setObjectName("emptyCanvasBar");
    m_emptyActionsBar->setStyleSheet("QFrame#emptyCanvasBar { background: transparent; border: none; }");
    auto* eh = new QHBoxLayout(m_emptyActionsBar);
    eh->setContentsMargins(0, 0, 0, 0);
    eh->setSpacing(6);

    auto* empImp = new QPushButton("Import 3D", m_emptyActionsBar);
    empImp->setObjectName("accentBtn");
    empImp->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Import, Qt::white));
    connect(empImp, &QPushButton::clicked, this, &ViewportWidget::importRequested);

    auto* empCube = new QPushButton("+ Cube", m_emptyActionsBar);
    empCube->setObjectName("canvasActionBtn");
    connect(empCube, &QPushButton::clicked, this, [this]() { emit quickSpawnRequested("cube"); });

    auto* empLight = new QPushButton("+ Light", m_emptyActionsBar);
    empLight->setObjectName("canvasActionBtn");
    connect(empLight, &QPushButton::clicked, this, [this]() { emit quickSpawnRequested("light_warm"); });

    auto* empHub = new QPushButton("Templates", m_emptyActionsBar);
    empHub->setObjectName("canvasActionBtn");
    empHub->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Level));
    connect(empHub, &QPushButton::clicked, this, &ViewportWidget::projectHubRequested);

    eh->addWidget(empImp);
    eh->addWidget(empCube);
    eh->addWidget(empLight);
    eh->addWidget(empHub);
    m_emptyActionsBar->hide();

    syncOverlayToolbarUi();
}

void ViewportWidget::updateEmptyOverlayVisibility() {
    if (!m_emptyActionsBar) return;
    const rmj_map* map = m_engine ? rmj_engine_get_map(m_engine) : nullptr;
    bool empty = (m_showHud && map && map->entity_count == 0U && map->terrain_vert_count == 0U && !m_dragFileHover);
    if (empty) {
        int barW = 400;
        int barH = 30;
        m_emptyActionsBar->setGeometry(width() / 2 - barW / 2, height() / 2 + 20, barW, barH);
        m_emptyActionsBar->show();
    } else {
        m_emptyActionsBar->hide();
    }
}

void ViewportWidget::syncOverlayToolbarUi() {
    if (!m_overlayBar) return;
    m_vpSelectBtn->setChecked(m_gizmoMode == GizmoMode::Select);
    m_vpMoveBtn->setChecked(m_gizmoMode == GizmoMode::Move);
    m_vpRotateBtn->setChecked(m_gizmoMode == GizmoMode::Rotate);
    m_vpScaleBtn->setChecked(m_gizmoMode == GizmoMode::Scale);

    if (m_vpSpaceBtn) {
        const QSignalBlocker bsp(m_vpSpaceBtn);
        bool loc = (m_gizmoSpace == GizmoSpace::Local);
        m_vpSpaceBtn->setChecked(loc);
        m_vpSpaceBtn->setText(loc ? "Local" : "World");
        m_vpSpaceBtn->setIcon(rmj_ui::makeStudioIcon(loc ? rmj_ui::StudioIcon::LocalSpace : rmj_ui::StudioIcon::WorldSpace));
    }

    const QSignalBlocker bs(m_vpSnapBtn);
    m_vpSnapBtn->setChecked(m_gridSnap);

    const QSignalBlocker bsh(m_vpShadingCombo);
    m_vpShadingCombo->setCurrentIndex((int)m_shadingMode);

    const QSignalBlocker bv(m_vpViewCombo);
    m_vpViewCombo->setCurrentIndex((int)m_viewPreset);
}

void ViewportWidget::setResolutionScale(float scale) {
    m_resScale = RMJ_CLAMP(scale, 0.25f, 1.0f);
    syncEngineSize();
    requestRedraw(2);
}

void ViewportWidget::setLastRaycastResult(const rmj_physics_hit& hit) {
    m_lastRayHit = hit;
    m_hasRayHit = true;
    update();
}

void ViewportWidget::requestRedraw(int frames) {
    if (frames < 1) frames = 1;
    if (m_forceRenderFrames < frames) m_forceRenderFrames = frames;
    updateEmptyOverlayVisibility();
    if (m_timer.isActive() && m_timer.remainingTime() > 20) {
        m_timer.start(1);
    }
    update();
}

void ViewportWidget::setSelection(EditorSelection sel) {
    m_selection = sel;
    update();
}

void ViewportWidget::setGizmoMode(GizmoMode mode) {
    m_gizmoMode = mode;
    syncOverlayToolbarUi();
    update();
}

void ViewportWidget::setGizmoSpace(GizmoSpace space) {
    m_gizmoSpace = space;
    syncOverlayToolbarUi();
    update();
}

void ViewportWidget::setGridSnap(bool enabled, float moveStep, float rotStepDeg, float scaleStep) {
    m_gridSnap = enabled;
    if (moveStep > 0.01f) m_snapMoveStep = moveStep;
    if (rotStepDeg > 0.5f) m_snapRotStepDeg = rotStepDeg;
    if (scaleStep > 0.01f) m_snapScaleStep = scaleStep;
    syncOverlayToolbarUi();
}

void ViewportWidget::setShowGrid(bool show) {
    m_showGrid = show;
    if (m_vpGridBtn) {
        const QSignalBlocker b(m_vpGridBtn);
        m_vpGridBtn->setChecked(show);
    }
    update();
}

void ViewportWidget::setShowBounds(bool show) {
    m_showBounds = show;
    if (m_vpBoundsBtn) {
        const QSignalBlocker b(m_vpBoundsBtn);
        m_vpBoundsBtn->setChecked(show);
    }
    update();
}

void ViewportWidget::setShowHud(bool show) {
    m_showHud = show;
    update();
}

void ViewportWidget::setPieActive(bool active) {
    m_pieActive = active;
    requestRedraw(2);
}

void ViewportWidget::setShadingMode(ShadingMode mode) {
    m_shadingMode = mode;
    m_rtFastPreviewActive = false;
    m_rtSettleCountdown = 0;
    if (m_engine) {
        rmj_rhi* rhi = rmj_engine_get_rhi(m_engine);
        if (mode == ShadingMode::Raytrace) {
            rmj_rhi_set_geo_debug_mode(rhi, RMJ_GEO_VIEW_LIT);
            rmj_engine_set_render_mode(m_engine, RMJ_RENDER_RAYTRACE);
        } else if (mode == ShadingMode::PathTrace) {
            rmj_rhi_set_geo_debug_mode(rhi, RMJ_GEO_VIEW_LIT);
            rmj_engine_set_render_mode(m_engine, RMJ_RENDER_PATHTRACE);
        } else {
            rmj_geo_debug_mode gm = RMJ_GEO_VIEW_LIT;
            if (mode == ShadingMode::Clay) gm = RMJ_GEO_VIEW_CLAY;
            else if (mode == ShadingMode::Normals) gm = RMJ_GEO_VIEW_NORMALS;
            else if (mode == ShadingMode::Slope) gm = RMJ_GEO_VIEW_SLOPE;
            else if (mode == ShadingMode::Curvature) gm = RMJ_GEO_VIEW_CURVATURE;
            rmj_rhi_set_geo_debug_mode(rhi, gm);
            rmj_engine_set_render_mode(m_engine, RMJ_RENDER_RASTER);
        }
    }
    syncEngineSize();
    syncOverlayToolbarUi();
    requestRedraw(2);
}

void ViewportWidget::setViewPreset(ViewPreset preset) {
    m_viewPreset = preset;
    if (!m_engine) return;
    switch (preset) {
        case ViewPreset::Top:
            rmj_engine_set_camera(m_engine, rmj_v3(0.0f, 18.0f, 0.01f), 0.0f, -1.52f);
            break;
        case ViewPreset::Front:
            rmj_engine_set_camera(m_engine, rmj_v3(0.0f, 2.5f, 14.0f), 0.0f, -0.04f);
            break;
        case ViewPreset::Side:
            rmj_engine_set_camera(m_engine, rmj_v3(14.0f, 2.5f, 0.0f), RMJ_PI * 0.5f, -0.04f);
            break;
        case ViewPreset::Perspective:
        default:
            rmj_engine_set_camera(m_engine, rmj_v3(0.0f, 3.2f, 9.5f), 0.0f, -0.18f);
            break;
    }
    syncOverlayToolbarUi();
    requestRedraw(2);
}

void ViewportWidget::resetCamera() {
    setViewPreset(ViewPreset::Perspective);
}

void ViewportWidget::focusOnEntityId(u32 entityId) {
    m_selection = {EditorSelType::Entity, entityId};
    focusOnSelection();
}

void ViewportWidget::focusOnSelection() {
    if (!m_engine || !m_selection.isValid()) return;
    rmj_vec3 pos{};
    if (!getSelectionOrigin(pos, nullptr)) return;

    float dist = 5.5f;
    if (m_selection.type == EditorSelType::Entity) {
        const rmj_map* map = rmj_engine_get_map(m_engine);
        int idx = findEntityIndexById(map, m_selection.id);
        if (idx >= 0) {
            const rmj_map_entity& ent = map->entities[idx];
            float ext = RMJ_MAX(ent.scale.x, RMJ_MAX(ent.scale.y, ent.scale.z));
            dist = RMJ_CLAMP(ext * 2.0f + 2.2f, 3.5f, 32.0f);
        }
    }
    rmj_engine_set_camera(m_engine, rmj_v3(pos.x, pos.y + dist * 0.42f, pos.z + dist), 0.0f, -0.35f);
    m_viewPreset = ViewPreset::Perspective;
    syncOverlayToolbarUi();
    requestRedraw(2);
}

void ViewportWidget::syncEngineSize() {
    if (!m_engine) return;
    bool isRtOrPt = (m_shadingMode == ShadingMode::Raytrace || m_shadingMode == ShadingMode::PathTrace);
    float effScale = (m_rtFastPreviewActive && isRtOrPt) ? RMJ_MIN(m_resScale, 0.35f) : m_resScale;
    u32 w = (u32)(width() * effScale);
    u32 h = (u32)(height() * effScale);
    if (w < 64) w = 64;
    if (h < 64) h = 64;
    rmj_engine_resize(m_engine, w, h);
}

void ViewportWidget::setActiveVehicle(u32 chassisEntId, const u32 wheelEntIds[4], const rmj_vehicle& veh) {
    m_vehChassisId = chassisEntId;
    for (int i = 0; i < 4; ++i) m_vehWheelIds[i] = wheelEntIds ? wheelEntIds[i] : 0U;
    m_vehicle = veh;
    m_hasVehicle = (chassisEntId != 0U && m_vehicle.chassis_body_id != 0U);
    requestRedraw(2);
}

void ViewportWidget::clearActiveVehicle() {
    bool wasDrive = m_driveMode;
    m_hasVehicle = false;
    m_driveMode = false;
    m_vehChassisId = 0U;
    for (int i = 0; i < 4; ++i) m_vehWheelIds[i] = 0U;
    std::memset(&m_vehicle, 0, sizeof(m_vehicle));
    std::memset(m_driveKeys, 0, sizeof(m_driveKeys));
    if (wasDrive) emit driveModeToggled(false);
}

bool ViewportWidget::autoDetectActiveVehicle() {
    if (!m_engine) return false;
    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
    if (!map) return false;

    u32 targetChassis = 0U;
    if (m_selection.type == EditorSelType::Entity && m_selection.id != 0U) {
        int sIdx = findEntityIndexById(map, m_selection.id);
        if (sIdx >= 0) {
            const rmj_map_entity& se = map->entities[sIdx];
            if (std::strncmp(se.name, "SportsCar", 9) == 0 || std::strncmp(se.name, "Offroad", 7) == 0) {
                targetChassis = se.id;
            } else if (std::strncmp(se.name, "Wheel_", 6) == 0 && se.parent_id != 0U) {
                targetChassis = se.parent_id;
            }
        }
    }

    int chIdx = (targetChassis != 0U) ? findEntityIndexById(map, targetChassis) : -1;
    if (chIdx < 0) {
        for (u32 i = 0; i < map->entity_count; ++i) {
            const char* nm = map->entities[i].name;
            if (std::strncmp(nm, "SportsCar", 9) == 0 || std::strncmp(nm, "Offroad", 7) == 0) {
                chIdx = (int)i;
                targetChassis = map->entities[i].id;
                break;
            }
        }
    }
    if (chIdx < 0) return false;

    rmj_map_entity& ch = map->entities[chIdx];
    ch.has_physics = true;
    ch.is_static = false;
    if (ch.mass < 200.0f) ch.mass = (std::strncmp(ch.name, "Offroad", 7) == 0) ? 1650.0f : 1180.0f;
    if (ch.physics_body_id == 0U && phys) {
        rmj_map_sync_entity_to_physics_ex(map, &ch, phys);
    }
    if (ch.physics_body_id == 0U) return false;

    bool isTruck = (ch.mass > 1400.0f || std::strncmp(ch.name, "Offroad", 7) == 0);
    rmj_vehicle veh{};
    rmj_vehicle_init(&veh, ch.physics_body_id, isTruck);

    u32 wIds[4]{};
    static const char* kWheelTags[4] = {"Wheel_FL", "Wheel_FR", "Wheel_RL", "Wheel_RR"};
    for (u32 i = 0; i < map->entity_count; ++i) {
        const rmj_map_entity& we = map->entities[i];
        if (we.parent_id != ch.id) continue;
        for (int k = 0; k < 4; ++k) {
            if (std::strncmp(we.name, kWheelTags[k], std::strlen(kWheelTags[k])) == 0) {
                wIds[k] = we.id;
            }
        }
    }
    setActiveVehicle(ch.id, wIds, veh);
    return true;
}

void ViewportWidget::setDriveMode(bool on) {
    if (on) {
        if (!autoDetectActiveVehicle() && !m_hasVehicle) {
            m_driveMode = false;
            emit driveModeToggled(false);
            return;
        }
        m_driveMode = true;
        std::memset(m_driveKeys, 0, sizeof(m_driveKeys));
        setFocus();
        requestRedraw(3);
    } else {
        m_driveMode = false;
        std::memset(m_driveKeys, 0, sizeof(m_driveKeys));
        requestRedraw(2);
    }
    emit driveModeToggled(m_driveMode);
    update();
}

void ViewportWidget::stepActiveVehicle(f32 dt) {
    if (!m_engine || !m_hasVehicle) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
    if (!map || !phys) return;

    int chIdx = findEntityIndexById(map, m_vehChassisId);
    if (chIdx < 0) {
        clearActiveVehicle();
        return;
    }
    rmj_map_entity& ch = map->entities[chIdx];
    if (ch.physics_body_id == 0U) rmj_map_sync_entity_to_physics_ex(map, &ch, phys);
    m_vehicle.chassis_body_id = ch.physics_body_id;

    f32 throttle = (m_driveKeys[0] ? 1.0f : 0.0f) - (m_driveKeys[1] ? 1.0f : 0.0f);
    f32 steer    = (m_driveKeys[2] ? 1.0f : 0.0f) - (m_driveKeys[3] ? 1.0f : 0.0f);
    rmj_vehicle_set_input(&m_vehicle, throttle, steer, m_driveKeys[4], m_driveKeys[5]);

    auto sampleTerrainFn = [](const void* ctx, f32 x, f32 z) -> f32 {
        return rmj_map_sample_terrain_height(static_cast<const rmj_map*>(ctx), x, z);
    };
    rmj_vehicle_step(&m_vehicle, phys, dt, sampleTerrainFn, map);
}

void ViewportWidget::onTick() {
    if (!m_engine) return;

    bool keysHeld = false;
    for (int k = 0; k < RMJ_KEY_COUNT; ++k) {
        if (m_input.keys[k]) {
            keysHeld = true;
            break;
        }
    }
    for (int dk = 0; dk < 6; ++dk) {
        if (m_driveKeys[dk]) { keysHeld = true; break; }
    }
    bool mouseMoved = (std::fabs(m_input.mouse_dx) > 0.01f) || (std::fabs(m_input.mouse_dy) > 0.01f);
    bool interacting = m_input.mouse_right || m_orbitDragging || m_panDragging || (m_dragAxis >= 0) || keysHeld || mouseMoved;
    bool isRtOrPt = (m_shadingMode == ShadingMode::Raytrace || m_shadingMode == ShadingMode::PathTrace);

    if (isRtOrPt && interacting) {
        if (!m_rtFastPreviewActive && m_resScale > 0.36f) {
            m_rtFastPreviewActive = true;
            syncEngineSize();
        }
        m_rtSettleCountdown = 8;
        m_forceRenderFrames = RMJ_MAX(m_forceRenderFrames, 1);
    } else if (m_rtFastPreviewActive) {
        if (--m_rtSettleCountdown <= 0) {
            m_rtFastPreviewActive = false;
            syncEngineSize();
            m_forceRenderFrames = RMJ_MAX(m_forceRenderFrames, 2);
        } else {
            m_forceRenderFrames = RMJ_MAX(m_forceRenderFrames, 1);
        }
    }

    rmj_engine_stats stats = rmj_engine_get_stats(m_engine);
    bool simPlaying = !rmj_engine_is_paused(m_engine);
    bool ptAccumulating = (m_shadingMode == ShadingMode::PathTrace) && (stats.pt_samples < 64U);
    bool driving = (m_driveMode && m_hasVehicle);
    bool vfxActive = (m_vfxManager && m_vfxManager->hasActiveParticles());
    if (vfxActive && (simPlaying || driving)) {
        m_vfxManager->step(isRtOrPt ? 0.028f : 0.024f);
    }
    bool needRender = simPlaying || driving || interacting || (m_forceRenderFrames > 0) || ptAccumulating;

    if (needRender) {
        if (driving) {
            stepActiveVehicle(0.016f);
        }
        rmj_input_state scaled = m_input;
        scaled.mouse_dx *= m_camSpeedMult;
        scaled.mouse_dy *= m_camSpeedMult;
        rmj_engine_inject_input(m_engine, &scaled);
        m_input.mouse_dx = 0.0f;
        m_input.mouse_dy = 0.0f;

        if (driving && !simPlaying) {
            rmj_engine_step_sim_only(m_engine, 0.016f);
        } else {
            rmj_engine_step(m_engine, 0.016f);
        }
        if (driving) {
            rmj_map* map = rmj_engine_get_map(m_engine);
            int chIdx = findEntityIndexById(map, m_vehChassisId);
            if (map && chIdx >= 0) {
                const rmj_map_entity& ch = map->entities[chIdx];
                for (int w = 0; w < 4; ++w) {
                    int wIdx = findEntityIndexById(map, m_vehWheelIds[w]);
                    if (wIdx < 0) continue;
                    const rmj_vehicle_wheel& vw = m_vehicle.wheels[w];
                    f32 suspDrop = m_vehicle.suspension_rest * (1.0f - vw.compression) * 0.55f;
                    rmj_vec3 localOff = rmj_v3(vw.local_offset.x, vw.local_offset.y - suspDrop, vw.local_offset.z);
                    map->entities[wIdx].pos = rmj_v3_add(ch.pos, rmj_quat_rotate(ch.rot, localOff));
                    rmj_quat qSteer = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), vw.steer_angle);
                    rmj_quat qSpin  = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0), -vw.spin_angle);
                    map->entities[wIdx].rot = rmj_quat_mul(ch.rot, rmj_quat_mul(qSteer, qSpin));
                }
                if (!m_input.mouse_right && !m_orbitDragging && m_viewPreset == ViewPreset::Perspective) {
                    rmj_vec3 fwd = rmj_v3_norm(rmj_quat_rotate(ch.rot, rmj_v3(0.0f, 0.0f, -1.0f)));
                    f32 yaw = std::atan2(-fwd.x, -fwd.z);
                    rmj_vec3 camTarget = rmj_v3_add(rmj_v3_sub(ch.pos, rmj_v3_scale(fwd, 8.6f)), rmj_v3(0.0f, 3.4f, 0.0f));
                    f32 minTerrainY = rmj_map_sample_terrain_height(map, camTarget.x, camTarget.z) + 1.2f;
                    if (camTarget.y < minTerrainY) camTarget.y = minTerrainY;
                    rmj_engine_set_camera(m_engine, camTarget, yaw, -0.24f);
                }
                rmj_engine_mark_scene_dirty(m_engine);
            }
        }
        if (m_forceRenderFrames > 0) m_forceRenderFrames--;

        if (m_shadingMode != ShadingMode::Wireframe) {
            u32 fw = 0, fh = 0;
            const u8* rgba = rmj_rhi_get_framebuffer_rgba8(rmj_engine_get_rhi(m_engine), &fw, &fh);
            if (rgba && fw > 0 && fh > 0) {
                if (m_frameImage.width() != (int)fw || m_frameImage.height() != (int)fh ||
                    m_frameImage.format() != QImage::Format_RGBA8888) {
                    m_frameImage = QImage((int)fw, (int)fh, QImage::Format_RGBA8888);
                }
                const size_t rowBytes = (size_t)fw * 4U;
                if ((size_t)m_frameImage.bytesPerLine() == rowBytes) {
                    std::memcpy(m_frameImage.bits(), rgba, rowBytes * (size_t)fh);
                } else {
                    for (u32 y = 0; y < fh; ++y) {
                        std::memcpy(m_frameImage.scanLine((int)y), rgba + (size_t)y * rowBytes, rowBytes);
                    }
                }
            }
        }

        emit frameStepped();
        update();
    } else if (vfxActive) {
        update();
    }

    int nextDelayMs = 90;
    if (simPlaying || driving || interacting || m_forceRenderFrames > 0) {
        nextDelayMs = isRtOrPt ? (m_rtFastPreviewActive ? 16 : 24) : 16;
    } else if (vfxActive) {
        nextDelayMs = 28;
    } else if (ptAccumulating) {
        nextDelayMs = 28;
    }
    m_timer.start(nextDelayMs);
}

void ViewportWidget::computeCameraMatrices(rmj_mat4& outView, rmj_mat4& outProj, rmj_vec3& outPos) const {
    f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &outPos, &yaw, &pitch);
    rmj_vec3 fwd = rmj_v3_norm(rmj_v3(
        -std::sin(yaw) * std::cos(pitch),
        std::sin(pitch),
        -std::cos(yaw) * std::cos(pitch)
    ));
    rmj_vec3 right = rmj_v3_norm(rmj_v3_cross(fwd, rmj_v3(0, 1, 0)));
    rmj_vec3 up = rmj_v3_cross(right, fwd);
    f32 aspect = (f32)RMJ_MAX(1, width()) / (f32)RMJ_MAX(1, height());
    f32 fov = 60.0f * (RMJ_PI / 180.0f);
    outView = rmj_mat4_look_at(outPos, rmj_v3_add(outPos, fwd), up);
    outProj = rmj_mat4_perspective(fov, aspect, 0.1f, 1200.0f);
}

bool ViewportWidget::projectWorldToScreen(rmj_vec3 wp, const rmj_mat4& vp, QPointF& outPt, float* outW) const {
    rmj_vec4 c = rmj_mat4_mul_v4(vp, rmj_v4(wp.x, wp.y, wp.z, 1.0f));
    if (outW) *outW = c.w;
    if (c.w <= 0.05f) return false;
    float iw = 1.0f / c.w;
    float sx = (c.x * iw * 0.5f + 0.5f) * (float)width();
    float sy = (0.5f - c.y * iw * 0.5f) * (float)height();
    outPt = QPointF(sx, sy);
    return true;
}

bool ViewportWidget::getSelectionOrigin(rmj_vec3& outPos, rmj_quat* outRot) const {
    if (!m_engine || !m_selection.isValid()) return false;
    const rmj_map* map = rmj_engine_get_map(m_engine);
    if (m_selection.type == EditorSelType::Entity) {
        int idx = findEntityIndexById(map, m_selection.id);
        if (idx < 0) return false;
        outPos = map->entities[idx].pos;
        if (outRot) *outRot = map->entities[idx].rot;
        return true;
    }
    if (m_selection.type == EditorSelType::Light) {
        if (!map || m_selection.id >= map->light_count) return false;
        outPos = map->lights[m_selection.id].pos;
        if (outRot) *outRot = rmj_quat_identity();
        return true;
    }
    if (m_selection.type == EditorSelType::Npc) {
        rmj_npc* npc = rmj_npc_get(rmj_engine_get_npcs(m_engine), m_selection.id);
        if (!npc) return false;
        outPos = npc->pos;
        if (outRot) *outRot = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), npc->yaw_rad);
        return true;
    }
    return false;
}

static float distPointToSegment(const QPointF& pt, const QPointF& a, const QPointF& b) {
    QPointF ab = b - a;
    float len2 = (float)(ab.x() * ab.x() + ab.y() * ab.y());
    if (len2 < 1e-4f) {
        QPointF d = pt - a;
        return std::sqrt((float)(d.x() * d.x() + d.y() * d.y()));
    }
    QPointF ap = pt - a;
    float t = (float)((ap.x() * ab.x() + ap.y() * ab.y()) / len2);
    t = RMJ_CLAMP(t, 0.0f, 1.0f);
    QPointF proj = a + ab * (double)t;
    QPointF d = pt - proj;
    return std::sqrt((float)(d.x() * d.x() + d.y() * d.y()));
}

void ViewportWidget::computeGizmoAxes(rmj_quat& outRot, rmj_vec3 outDirs[3]) const {
    rmj_vec3 dummyPos{};
    rmj_quat selRot = rmj_quat_identity();
    getSelectionOrigin(dummyPos, &selRot);
    bool useLocal = (m_gizmoSpace == GizmoSpace::Local || m_gizmoMode == GizmoMode::Scale);
    outRot = useLocal ? selRot : rmj_quat_identity();
    outDirs[0] = rmj_quat_rotate(outRot, rmj_v3(1, 0, 0));
    outDirs[1] = rmj_quat_rotate(outRot, rmj_v3(0, 1, 0));
    outDirs[2] = rmj_quat_rotate(outRot, rmj_v3(0, 0, 1));
}

void ViewportWidget::getEntityLocalBounds(const rmj_map* map, const rmj_map_entity& ent, rmj_vec3& bmin, rmj_vec3& bmax) {
    if (ent.custom_mesh_id > 0U && map) {
        const rmj_mesh_asset* cm = rmj_map_find_mesh(map, ent.custom_mesh_id);
        if (cm) {
            bmin = cm->bounds.min;
            bmax = cm->bounds.max;
            return;
        }
    }
    if (ent.mesh_kind == RMJ_MESH_PLANE) {
        bmin = rmj_v3(-0.5f, -0.04f, -0.5f);
        bmax = rmj_v3( 0.5f,  0.04f,  0.5f);
    } else if (ent.mesh_kind == RMJ_MESH_BIPED_SKINNED) {
        bmin = rmj_v3(-0.50f, -0.95f, -0.35f);
        bmax = rmj_v3( 0.50f,  1.05f,  0.35f);
    } else {
        bmin = rmj_v3(-0.5f, -0.5f, -0.5f);
        bmax = rmj_v3( 0.5f,  0.5f,  0.5f);
    }
}

int ViewportWidget::hitTestGizmoAxis(const QPoint& pt) const {
    if (!m_engine || m_gizmoMode == GizmoMode::Select || !m_selection.isValid()) return -1;
    rmj_vec3 origin{};
    if (!getSelectionOrigin(origin, nullptr)) return -1;

    rmj_mat4 view{}, proj{};
    rmj_vec3 camPos{};
    computeCameraMatrices(view, proj, camPos);
    rmj_mat4 vp = rmj_mat4_mul(proj, view);

    float camDist = rmj_v3_len(rmj_v3_sub(origin, camPos));
    float gizmoRadius = RMJ_CLAMP(camDist * 0.18f, 0.55f, 14.0f);

    rmj_quat gizmoRot{};
    rmj_vec3 axes[3]{};
    computeGizmoAxes(gizmoRot, axes);
    int bestAxis = -1;
    float bestDist = 14.0f;

    if (m_gizmoMode == GizmoMode::Rotate) {
        /* Hit-test distance to each orthogonal rotation ring projected to screen */
        static const rmj_vec3 uVecs[3] = {{0, 1, 0}, {1, 0, 0}, {1, 0, 0}};
        static const rmj_vec3 vVecs[3] = {{0, 0, 1}, {0, 0, 1}, {0, 1, 0}};
        constexpr int N = 28;
        for (int a = 0; a < 3; ++a) {
            rmj_vec3 uW = rmj_quat_rotate(gizmoRot, uVecs[a]);
            rmj_vec3 vW = rmj_quat_rotate(gizmoRot, vVecs[a]);
            QPointF prev;
            bool hasPrev = false;
            for (int k = 0; k <= N; ++k) {
                float th = (float)k / (float)N * (2.0f * RMJ_PI);
                rmj_vec3 ringW = rmj_v3_add(origin, rmj_v3_scale(
                    rmj_v3_add(rmj_v3_scale(uW, std::cos(th)), rmj_v3_scale(vW, std::sin(th))),
                    gizmoRadius * 0.92f
                ));
                QPointF cur;
                bool ok = projectWorldToScreen(ringW, vp, cur);
                if (ok && hasPrev) {
                    float d = distPointToSegment(QPointF(pt), prev, cur);
                    if (d < bestDist) {
                        bestDist = d;
                        bestAxis = a;
                    }
                }
                prev = cur;
                hasPrev = ok;
            }
        }
        return bestAxis;
    }

    QPointF pOrigin;
    if (!projectWorldToScreen(origin, vp, pOrigin)) return -1;
    for (int a = 0; a < 3; ++a) {
        QPointF pTip;
        if (!projectWorldToScreen(rmj_v3_add(origin, rmj_v3_scale(axes[a], gizmoRadius)), vp, pTip)) continue;
        float d = distPointToSegment(QPointF(pt), pOrigin, pTip);
        if (d < bestDist) {
            bestDist = d;
            bestAxis = a;
        }
    }
    if (bestAxis >= 0 && bestDist <= 9.0f) return bestAxis;

    /* Check XY (3), XZ (4), YZ (5) planar handles in Move mode */
    if (m_gizmoMode == GizmoMode::Move) {
        static const int pairA[3] = {0, 0, 1};
        static const int pairB[3] = {1, 2, 2};
        float ps = gizmoRadius * 0.34f;
        for (int pIdx = 0; pIdx < 3; ++pIdx) {
            rmj_vec3 da = rmj_v3_scale(axes[pairA[pIdx]], ps);
            rmj_vec3 db = rmj_v3_scale(axes[pairB[pIdx]], ps);
            QPointF c0, c1, c2, c3;
            if (projectWorldToScreen(origin, vp, c0) &&
                projectWorldToScreen(rmj_v3_add(origin, da), vp, c1) &&
                projectWorldToScreen(rmj_v3_add(rmj_v3_add(origin, da), db), vp, c2) &&
                projectWorldToScreen(rmj_v3_add(origin, db), vp, c3)) {
                QPolygonF quad;
                quad << c0 << c1 << c2 << c3;
                if (quad.containsPoint(QPointF(pt), Qt::OddEvenFill)) {
                    return 3 + pIdx;
                }
            }
        }
    }
    return bestAxis;
}

static bool rayIntersectsLocalAABB(rmj_vec3 ro, rmj_vec3 rd, rmj_vec3 bmin, rmj_vec3 bmax, float* outT) {
    float tmin = 0.05f, tmax = 500.0f;
    const float* o = &ro.x;
    const float* d = &rd.x;
    const float* mn = &bmin.x;
    const float* mx = &bmax.x;
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(d[i]) < 1e-6f) {
            if (o[i] < mn[i] || o[i] > mx[i]) return false;
        } else {
            float invD = 1.0f / d[i];
            float t1 = (mn[i] - o[i]) * invD;
            float t2 = (mx[i] - o[i]) * invD;
            if (t1 > t2) { float tmp = t1; t1 = t2; t2 = tmp; }
            tmin = RMJ_MAX(tmin, t1);
            tmax = RMJ_MIN(tmax, t2);
            if (tmin > tmax) return false;
        }
    }
    *outT = tmin;
    return true;
}

EditorSelection ViewportWidget::pickActorAtScreen(const QPoint& pt) const {
    if (!m_engine) return {};
    const rmj_map* map = rmj_engine_get_map(m_engine);
    const rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);

    rmj_mat4 view{}, proj{};
    rmj_vec3 camPos{};
    computeCameraMatrices(view, proj, camPos);
    rmj_mat4 vp = rmj_mat4_mul(proj, view);
    rmj_mat4 invVP = rmj_mat4_inverse(vp);

    /* 1. Priority screen-space pick on Point Light icons */
    if (map) {
        float bestLDist = 18.0f;
        int bestL = -1;
        for (u32 i = 0; i < map->light_count; ++i) {
            QPointF lp;
            if (!projectWorldToScreen(map->lights[i].pos, vp, lp)) continue;
            float d = std::hypot((float)(pt.x() - lp.x()), (float)(pt.y() - lp.y()));
            if (d < bestLDist) {
                bestLDist = d;
                bestL = (int)i;
            }
        }
        if (bestL >= 0) return {EditorSelType::Light, (u32)bestL};
    }

    float nx = 2.0f * ((float)pt.x() / (float)RMJ_MAX(1, width())) - 1.0f;
    float ny = 1.0f - 2.0f * ((float)pt.y() / (float)RMJ_MAX(1, height()));
    rmj_vec4 farW = rmj_mat4_mul_v4(invVP, rmj_v4(nx, ny, 1.0f, 1.0f));
    if (std::fabs(farW.w) < 1e-6f) return {};
    rmj_vec3 farP = rmj_v3(farW.x / farW.w, farW.y / farW.w, farW.z / farW.w);
    rmj_vec3 rayDir = rmj_v3_norm(rmj_v3_sub(farP, camPos));

    EditorSelection bestSolid{};
    float bestSolidT = 1e9f;
    EditorSelection bestPlane{};
    float bestPlaneT = 1e9f;

    /* 2. Raycast against Map Entities */
    if (map) {
        for (u32 i = 0; i < map->entity_count; ++i) {
            const rmj_map_entity& ent = map->entities[i];
            if (ent.editor_hidden) continue;
            rmj_mat4 invM = rmj_mat4_inverse(rmj_mat4_trs(ent.pos, ent.rot, ent.scale));
            rmj_vec4 lo = rmj_mat4_mul_v4(invM, rmj_v4(camPos.x, camPos.y, camPos.z, 1.0f));
            rmj_vec4 ld = rmj_mat4_mul_v4(invM, rmj_v4(rayDir.x, rayDir.y, rayDir.z, 0.0f));

            rmj_vec3 bmin{}, bmax{};
            getEntityLocalBounds(map, ent, bmin, bmax);
            float t = 0.0f;
            if (rayIntersectsLocalAABB(rmj_v3(lo.x, lo.y, lo.z), rmj_v3(ld.x, ld.y, ld.z), bmin, bmax, &t)) {
                if (ent.mesh_kind == RMJ_MESH_PLANE && ent.custom_mesh_id == 0U) {
                    if (t < bestPlaneT) { bestPlaneT = t; bestPlane = {EditorSelType::Entity, ent.id}; }
                } else {
                    if (t < bestSolidT) { bestSolidT = t; bestSolid = {EditorSelType::Entity, ent.id}; }
                }
            }
        }
    }

    /* 3. Raycast against AI NPCs (capsule bounds) */
    if (nw) {
        u32 ncnt = rmj_npc_count(nw);
        for (u32 i = 0; i < ncnt; ++i) {
            const rmj_npc* npc = rmj_npc_at(nw, i);
            if (!npc) continue;
            rmj_vec3 ro = rmj_v3_sub(camPos, npc->pos);
            float t = 0.0f;
            if (rayIntersectsLocalAABB(ro, rayDir, rmj_v3(-0.45f, -0.95f, -0.45f), rmj_v3(0.45f, 1.05f, 0.45f), &t)) {
                if (t < bestSolidT) {
                    bestSolidT = t;
                    bestSolid = {EditorSelType::Npc, npc->id};
                }
            }
        }
    }

    if (bestSolid.isValid()) return bestSolid;
    if (bestPlane.isValid()) return bestPlane;
    if (map && map->terrain_vert_count > 0 && rayDir.y < -0.02f) {
        return {EditorSelType::Terrain, 0U};
    }
    return {};
}

void ViewportWidget::drawEditorGrid(QPainter& p, const rmj_mat4& vp, rmj_vec3 camPos) {
    float camH = RMJ_MAX(2.0f, std::fabs(camPos.y));
    float step = (camH > 45.0f) ? 8.0f : (camH > 18.0f ? 2.0f : 1.0f);
    int halfCells = 24;
    float cx = std::floor(camPos.x / step) * step;
    float cz = std::floor(camPos.z / step) * step;
    float minX = cx - (float)halfCells * step;
    float maxX = cx + (float)halfCells * step;
    float minZ = cz - (float)halfCells * step;
    float maxZ = cz + (float)halfCells * step;

    for (int i = -halfCells; i <= halfCells; ++i) {
        float wx = cx + (float)i * step;
        float wz = cz + (float)i * step;
        bool major = ((int)std::llround(wx / step) % 5 == 0);
        bool majorZ = ((int)std::llround(wz / step) % 5 == 0);

        p.setPen(QPen(major ? QColor(86, 94, 110, 125) : QColor(58, 64, 76, 65), major ? 1.1 : 0.8));
        QPointF a, b;
        if (projectWorldToScreen(rmj_v3(wx, 0.0f, minZ), vp, a) &&
            projectWorldToScreen(rmj_v3(wx, 0.0f, maxZ), vp, b)) {
            p.drawLine(a, b);
        }
        p.setPen(QPen(majorZ ? QColor(86, 94, 110, 125) : QColor(58, 64, 76, 65), majorZ ? 1.1 : 0.8));
        if (projectWorldToScreen(rmj_v3(minX, 0.0f, wz), vp, a) &&
            projectWorldToScreen(rmj_v3(maxX, 0.0f, wz), vp, b)) {
            p.drawLine(a, b);
        }
    }
    /* World origin X and Z axes */
    QPointF x0, x1, z0, z1;
    if (projectWorldToScreen(rmj_v3(minX, 0.0f, 0.0f), vp, x0) &&
        projectWorldToScreen(rmj_v3(maxX, 0.0f, 0.0f), vp, x1)) {
        p.setPen(QPen(QColor(220, 68, 68, 175), 1.6));
        p.drawLine(x0, x1);
    }
    if (projectWorldToScreen(rmj_v3(0.0f, 0.0f, minZ), vp, z0) &&
        projectWorldToScreen(rmj_v3(0.0f, 0.0f, maxZ), vp, z1)) {
        p.setPen(QPen(QColor(59, 130, 246, 175), 1.6));
        p.drawLine(z0, z1);
    }
}

void ViewportWidget::drawWireframeScene(QPainter& p, const rmj_mat4& vp) {
    const rmj_map* map = rmj_engine_get_map(m_engine);
    if (map) {
        u32 meshCount = 0;
        const rmj_render_mesh* meshes = rmj_map_get_render_meshes(map, &meshCount);
        bool drawMeshEdges = (m_shadingMode == ShadingMode::Wireframe) && meshes && meshCount > 0;

        if (drawMeshEdges && map->terrain_vert_count > 0 && RMJ_MESH_TERRAIN < meshCount) {
            const rmj_render_mesh& tm = meshes[RMJ_MESH_TERRAIN];
            if (tm.vertices && tm.indices && tm.index_count >= 3) {
                rmj_mat4 tmodel = rmj_mat4_translate(rmj_v3(0.0f, -0.02f, 0.0f));
                p.setPen(QPen(QColor(64, 118, 178, 115), 0.9));
                u32 tcnt = tm.index_count / 3U;
                u32 step = (tcnt > 600U) ? (tcnt / 600U) : 1U;
                for (u32 t = 0; t < tcnt; t += step) {
                    u32 i0 = tm.indices[t * 3 + 0];
                    u32 i1 = tm.indices[t * 3 + 1];
                    u32 i2 = tm.indices[t * 3 + 2];
                    if (i0 >= tm.vertex_count || i1 >= tm.vertex_count || i2 >= tm.vertex_count) continue;
                    QPointF s0, s1, s2;
                    rmj_vec4 w0 = rmj_mat4_mul_v4(tmodel, rmj_v4(tm.vertices[i0].pos.x, tm.vertices[i0].pos.y, tm.vertices[i0].pos.z, 1.0f));
                    rmj_vec4 w1 = rmj_mat4_mul_v4(tmodel, rmj_v4(tm.vertices[i1].pos.x, tm.vertices[i1].pos.y, tm.vertices[i1].pos.z, 1.0f));
                    rmj_vec4 w2 = rmj_mat4_mul_v4(tmodel, rmj_v4(tm.vertices[i2].pos.x, tm.vertices[i2].pos.y, tm.vertices[i2].pos.z, 1.0f));
                    bool k0 = projectWorldToScreen(rmj_v3(w0.x, w0.y, w0.z), vp, s0);
                    bool k1 = projectWorldToScreen(rmj_v3(w1.x, w1.y, w1.z), vp, s1);
                    bool k2 = projectWorldToScreen(rmj_v3(w2.x, w2.y, w2.z), vp, s2);
                    if (k0 && k1) p.drawLine(s0, s1);
                    if (k1 && k2) p.drawLine(s1, s2);
                    if (k2 && k0) p.drawLine(s2, s0);
                }
            }
        }

        static const int edges[12][2] = {
            {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7}
        };
        for (u32 i = 0; i < map->entity_count; ++i) {
            const rmj_map_entity& ent = map->entities[i];
            if (ent.editor_hidden) continue;
            rmj_mat4 model = rmj_mat4_trs(ent.pos, ent.rot, ent.scale);
            QColor wireCol = ent.is_static ? QColor(88, 166, 255, 175) : QColor(74, 222, 128, 190);

            if (drawMeshEdges) {
                u32 mid = (u32)ent.mesh_kind;
                if (ent.custom_mesh_id > 0U) {
                    for (u32 c = 0; c < map->custom_mesh_count; ++c) {
                        if (map->custom_meshes[c].id == ent.custom_mesh_id) {
                            mid = 6U + c;
                            break;
                        }
                    }
                }
                if (mid < meshCount && meshes[mid].vertices && meshes[mid].indices && meshes[mid].index_count >= 3U) {
                    const rmj_render_mesh& m = meshes[mid];
                    p.setPen(QPen(wireCol, 1.0));
                    u32 tcnt = m.index_count / 3U;
                    u32 step = (tcnt > 450U) ? (tcnt / 450U) : 1U;
                    for (u32 t = 0; t < tcnt; t += step) {
                        u32 i0 = m.indices[t * 3 + 0];
                        u32 i1 = m.indices[t * 3 + 1];
                        u32 i2 = m.indices[t * 3 + 2];
                        if (i0 >= m.vertex_count || i1 >= m.vertex_count || i2 >= m.vertex_count) continue;
                        QPointF s0, s1, s2;
                        rmj_vec4 w0 = rmj_mat4_mul_v4(model, rmj_v4(m.vertices[i0].pos.x, m.vertices[i0].pos.y, m.vertices[i0].pos.z, 1.0f));
                        rmj_vec4 w1 = rmj_mat4_mul_v4(model, rmj_v4(m.vertices[i1].pos.x, m.vertices[i1].pos.y, m.vertices[i1].pos.z, 1.0f));
                        rmj_vec4 w2 = rmj_mat4_mul_v4(model, rmj_v4(m.vertices[i2].pos.x, m.vertices[i2].pos.y, m.vertices[i2].pos.z, 1.0f));
                        bool k0 = projectWorldToScreen(rmj_v3(w0.x, w0.y, w0.z), vp, s0);
                        bool k1 = projectWorldToScreen(rmj_v3(w1.x, w1.y, w1.z), vp, s1);
                        bool k2 = projectWorldToScreen(rmj_v3(w2.x, w2.y, w2.z), vp, s2);
                        if (k0 && k1) p.drawLine(s0, s1);
                        if (k1 && k2) p.drawLine(s1, s2);
                        if (k2 && k0) p.drawLine(s2, s0);
                    }
                }
            }

            if (m_showBounds) {
                rmj_vec3 bmin{}, bmax{};
                getEntityLocalBounds(map, ent, bmin, bmax);
                rmj_vec3 lc[8] = {
                    {bmin.x, bmin.y, bmin.z}, {bmax.x, bmin.y, bmin.z}, {bmax.x, bmax.y, bmin.z}, {bmin.x, bmax.y, bmin.z},
                    {bmin.x, bmin.y, bmax.z}, {bmax.x, bmin.y, bmax.z}, {bmax.x, bmax.y, bmax.z}, {bmin.x, bmax.y, bmax.z}
                };
                QPointF sc[8];
                bool ok[8]{};
                for (int k = 0; k < 8; ++k) {
                    rmj_vec4 w4 = rmj_mat4_mul_v4(model, rmj_v4(lc[k].x, lc[k].y, lc[k].z, 1.0f));
                    ok[k] = projectWorldToScreen(rmj_v3(w4.x, w4.y, w4.z), vp, sc[k]);
                }
                QColor bCol = drawMeshEdges ? QColor(245, 158, 11, 130) : wireCol;
                p.setPen(QPen(bCol, 1.1));
                for (int e = 0; e < 12; ++e) {
                    if (ok[edges[e][0]] && ok[edges[e][1]]) {
                        p.drawLine(sc[edges[e][0]], sc[edges[e][1]]);
                    }
                }
            }
        }
    }

    const rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    if (nw) {
        static const int k_boneLinks[6][2] = {
            {RMJ_BONE_PELVIS, RMJ_BONE_SPINE},
            {RMJ_BONE_SPINE,  RMJ_BONE_HEAD},
            {RMJ_BONE_SPINE,  RMJ_BONE_ARM_L},
            {RMJ_BONE_SPINE,  RMJ_BONE_ARM_R},
            {RMJ_BONE_PELVIS, RMJ_BONE_LEG_L},
            {RMJ_BONE_PELVIS, RMJ_BONE_LEG_R}
        };
        u32 ncnt = rmj_npc_count(nw);
        p.setPen(QPen(QColor(244, 114, 182, 195), 1.4));
        for (u32 i = 0; i < ncnt; ++i) {
            const rmj_npc* npc = rmj_npc_at(nw, i);
            if (!npc) continue;
            QPointF bpts[RMJ_BONE_COUNT];
            bool bok[RMJ_BONE_COUNT]{};
            for (u32 b = 0; b < RMJ_BONE_COUNT; ++b) {
                bok[b] = projectWorldToScreen(npc->bones[b].world_pos, vp, bpts[b]);
            }
            for (int l = 0; l < 6; ++l) {
                int a = k_boneLinks[l][0], b = k_boneLinks[l][1];
                if (bok[a] && bok[b]) p.drawLine(bpts[a], bpts[b]);
            }
            if (bok[RMJ_BONE_HEAD]) p.drawEllipse(bpts[RMJ_BONE_HEAD], 4.5, 4.5);
        }
    }
}

void ViewportWidget::drawLightMarkers(QPainter& p, const rmj_mat4& vp) {
    const rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;

    for (u32 i = 0; i < map->light_count; ++i) {
        const rmj_pt_light& l = map->lights[i];
        QPointF pt;
        if (!projectWorldToScreen(l.pos, vp, pt)) continue;

        bool selected = (m_selection.type == EditorSelType::Light && m_selection.id == i);
        QColor lc(
            RMJ_CLAMP((int)(l.color.x * 255.0f), 0, 255),
            RMJ_CLAMP((int)(l.color.y * 255.0f), 0, 255),
            RMJ_CLAMP((int)(l.color.z * 255.0f), 0, 255)
        );
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(lc.red(), lc.green(), lc.blue(), selected ? 85 : 42));
        p.drawEllipse(pt, selected ? 14.0 : 11.0, selected ? 14.0 : 11.0);

        p.setBrush(QColor(lc.red(), lc.green(), lc.blue(), 225));
        p.setPen(QPen(selected ? QColor(251, 191, 36) : QColor(235, 240, 248, 220), selected ? 2.2 : 1.2));
        p.drawEllipse(pt, 6.0, 6.0);

        QString tag = QString("L%1").arg(i);
        QFont tf = font();
        tf.setPointSize(7);
        tf.setBold(selected);
        p.setFont(tf);
        QRectF pill(pt.x() + 9.0, pt.y() - 8.0, 24.0, 15.0);
        p.setPen(QPen(selected ? QColor(251, 191, 36, 200) : QColor(45, 50, 62, 180), 1.0));
        p.setBrush(QColor(13, 15, 20, 195));
        p.drawRoundedRect(pill, 3.0, 3.0);
        p.setPen(selected ? QColor(253, 224, 71) : QColor(216, 222, 233));
        p.drawText(pill, Qt::AlignCenter, tag);
    }
}

void ViewportWidget::drawVfxParticles(QPainter& p, const rmj_mat4& vp) {
    if (!m_vfxManager) return;
    const auto& emitters = m_vfxManager->emitters();
    if (emitters.empty()) return;

    struct DrawParticle {
        QPointF pt;
        QPointF prevPt;
        bool hasPrev;
        float depthW;
        float radiusPx;
        QColor color;
        rmj_ui::VfxRenderStyle style;
    };
    std::vector<DrawParticle> drawList;
    drawList.reserve(512);

    for (size_t ei = 0; ei < emitters.size(); ++ei) {
        const auto& em = emitters[ei];
        bool softCloud = (em.renderStyle == rmj_ui::VfxRenderStyle::SoftCloud);
        for (const auto& pt : em.particles) {
            QPointF scr;
            float w = 1.0f;
            if (!projectWorldToScreen(pt.pos, vp, scr, &w) || w <= 0.12f) continue;
            QPointF prevScr = scr;
            bool hasPrev = false;
            if (em.renderStyle == rmj_ui::VfxRenderStyle::MotionStreak ||
                em.renderStyle == rmj_ui::VfxRenderStyle::LightningArc) {
                rmj_vec3 tail = rmj_v3_sub(pt.pos, rmj_v3_scale(pt.vel, 0.055f));
                float tw = 1.0f;
                if (projectWorldToScreen(tail, vp, prevScr, &tw) && tw > 0.12f) {
                    hasPrev = true;
                }
            }
            float t = RMJ_CLAMP(pt.age / RMJ_MAX(0.05f, pt.maxAge), 0.0f, 1.0f);
            float fade = (t < 0.15f) ? (t / 0.15f) : (1.0f - (t - 0.15f) / 0.85f);
            fade = RMJ_CLAMP(fade, 0.0f, 1.0f);

            int r = (int)((1.0f - t) * em.startColor.red() + t * em.endColor.red());
            int g = (int)((1.0f - t) * em.startColor.green() + t * em.endColor.green());
            int b = (int)((1.0f - t) * em.startColor.blue() + t * em.endColor.blue());
            int a = (int)(fade * (softCloud ? 165.0f : 235.0f));
            float px = RMJ_CLAMP((pt.size * (float)height() * 0.55f) / w, 1.8f, 64.0f);
            drawList.push_back({scr, prevScr, hasPrev, w, px, QColor(r, g, b, a), em.renderStyle});
        }
    }

    std::sort(drawList.begin(), drawList.end(), [](const DrawParticle& a, const DrawParticle& b) {
        return a.depthW > b.depthW;
    });

    p.save();
    for (size_t idx = 0; idx < drawList.size(); ++idx) {
        const auto& dp = drawList[idx];
        bool isSoft = (dp.style == rmj_ui::VfxRenderStyle::SoftCloud);
        p.setCompositionMode(isSoft ? QPainter::CompositionMode_SourceOver : QPainter::CompositionMode_Plus);

        if (dp.style == rmj_ui::VfxRenderStyle::MotionStreak && dp.hasPrev) {
            QPen glowPen(QColor(dp.color.red(), dp.color.green(), dp.color.blue(), dp.color.alpha() / 2),
                         std::max(2.2, (double)dp.radiusPx * 0.9), Qt::SolidLine, Qt::RoundCap);
            p.setPen(glowPen);
            p.drawLine(dp.prevPt, dp.pt);
            QPen corePen(QColor(255, 255, 255, std::min(255, dp.color.alpha())),
                         std::max(1.0, (double)dp.radiusPx * 0.35), Qt::SolidLine, Qt::RoundCap);
            p.setPen(corePen);
            p.drawLine(dp.prevPt, dp.pt);
        } else if (dp.style == rmj_ui::VfxRenderStyle::LightningArc) {
            QPointF pA = dp.hasPrev ? dp.prevPt : (dp.pt + QPointF(-dp.radiusPx * 1.4, -dp.radiusPx));
            QPointF mid = QPointF((pA.x() + dp.pt.x()) * 0.5, (pA.y() + dp.pt.y()) * 0.5);
            double jx = ((idx % 3 == 0) ? 1.0 : -1.0) * (double)dp.radiusPx * 0.75;
            double jy = ((idx % 2 == 0) ? -1.0 : 1.0) * (double)dp.radiusPx * 0.65;
            QPointF kink = mid + QPointF(jx, jy);
            QPolygonF bolt;
            bolt << pA << kink << dp.pt;
            p.setPen(QPen(QColor(dp.color.red(), dp.color.green(), dp.color.blue(), dp.color.alpha() / 2),
                          std::max(3.0, (double)dp.radiusPx * 0.8), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            p.drawPolyline(bolt);
            p.setPen(QPen(QColor(245, 252, 255, std::min(255, dp.color.alpha())),
                          1.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            p.drawPolyline(bolt);
        } else {
            QRadialGradient grad(dp.pt, dp.radiusPx);
            if (isSoft) {
                grad.setColorAt(0.0, dp.color);
                grad.setColorAt(0.55, QColor(dp.color.red(), dp.color.green(), dp.color.blue(), dp.color.alpha() / 2));
                grad.setColorAt(1.0, QColor(dp.color.red(), dp.color.green(), dp.color.blue(), 0));
            } else {
                grad.setColorAt(0.0, QColor(255, 255, 255, std::min(255, dp.color.alpha())));
                grad.setColorAt(0.35, dp.color);
                grad.setColorAt(1.0, QColor(dp.color.red(), dp.color.green(), dp.color.blue(), 0));
            }
            p.setPen(Qt::NoPen);
            p.setBrush(grad);
            p.drawEllipse(dp.pt, dp.radiusPx, dp.radiusPx);
        }
    }

    p.setCompositionMode(QPainter::CompositionMode_SourceOver);
    for (size_t ei = 0; ei < emitters.size(); ++ei) {
        const auto& em = emitters[ei];
        QPointF scr;
        if (!projectWorldToScreen(em.pos, vp, scr)) continue;
        QPolygonF diamond;
        diamond << QPointF(scr.x(), scr.y() - 7.0)
                << QPointF(scr.x() + 7.0, scr.y())
                << QPointF(scr.x(), scr.y() + 7.0)
                << QPointF(scr.x() - 7.0, scr.y());
        p.setPen(QPen(em.active ? QColor(56, 189, 248) : QColor(148, 163, 184), 1.5));
        p.setBrush(QColor(15, 23, 42, 210));
        p.drawPolygon(diamond);
    }
    p.restore();
}

void ViewportWidget::drawSelectionAndGizmo(QPainter& p, const rmj_mat4& vp, rmj_vec3 camPos) {
    if (!m_selection.isValid()) return;
    rmj_vec3 origin{};
    if (!getSelectionOrigin(origin, nullptr)) return;

    /* 1. Selected Bounds Wireframe */
    if (m_selection.type == EditorSelType::Entity) {
        const rmj_map* map = rmj_engine_get_map(m_engine);
        int idx = findEntityIndexById(map, m_selection.id);
        if (idx >= 0) {
            const rmj_map_entity& ent = map->entities[idx];
            rmj_mat4 model = rmj_mat4_trs(ent.pos, ent.rot, ent.scale);
            rmj_vec3 bmin{}, bmax{};
            getEntityLocalBounds(map, ent, bmin, bmax);
            rmj_vec3 lc[8] = {
                {bmin.x, bmin.y, bmin.z}, {bmax.x, bmin.y, bmin.z}, {bmax.x, bmax.y, bmin.z}, {bmin.x, bmax.y, bmin.z},
                {bmin.x, bmin.y, bmax.z}, {bmax.x, bmin.y, bmax.z}, {bmax.x, bmax.y, bmax.z}, {bmin.x, bmax.y, bmax.z}
            };
            QPointF sc[8];
            bool ok[8]{};
            for (int i = 0; i < 8; ++i) {
                rmj_vec4 w4 = rmj_mat4_mul_v4(model, rmj_v4(lc[i].x, lc[i].y, lc[i].z, 1.0f));
                ok[i] = projectWorldToScreen(rmj_v3(w4.x, w4.y, w4.z), vp, sc[i]);
            }
            static const int edges[12][2] = {
                {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7}
            };
            p.setPen(QPen(QColor(251, 191, 36, 235), 1.8));
            for (int e = 0; e < 12; ++e) {
                if (ok[edges[e][0]] && ok[edges[e][1]]) p.drawLine(sc[edges[e][0]], sc[edges[e][1]]);
            }
        }
    } else if (m_selection.type == EditorSelType::Npc) {
        QPointF pBot, pTop;
        if (projectWorldToScreen(rmj_v3_add(origin, rmj_v3(0, -0.85f, 0)), vp, pBot) &&
            projectWorldToScreen(rmj_v3_add(origin, rmj_v3(0,  0.95f, 0)), vp, pTop)) {
            p.setPen(QPen(QColor(251, 191, 36, 235), 2.0, Qt::DashLine));
            p.drawLine(pBot, pTop);
            p.drawEllipse(pTop, 10.0, 10.0);
        }
    }

    if (m_gizmoMode == GizmoMode::Select) return;

    float camDist = rmj_v3_len(rmj_v3_sub(origin, camPos));
    float gizmoRadius = RMJ_CLAMP(camDist * 0.18f, 0.55f, 14.0f);
    const QColor baseCols[3] = {QColor(239, 68, 68), QColor(34, 197, 94), QColor(59, 130, 246)};
    static const char* names[3] = {"X", "Y", "Z"};

    rmj_quat gizmoRot{};
    rmj_vec3 dirs[3]{};
    computeGizmoAxes(gizmoRot, dirs);

    if (m_gizmoMode == GizmoMode::Rotate) {
        static const rmj_vec3 uVecs[3] = {{0, 1, 0}, {1, 0, 0}, {1, 0, 0}};
        static const rmj_vec3 vVecs[3] = {{0, 0, 1}, {0, 0, 1}, {0, 1, 0}};
        constexpr int N = 36;
        for (int a = 0; a < 3; ++a) {
            rmj_vec3 uW = rmj_quat_rotate(gizmoRot, uVecs[a]);
            rmj_vec3 vW = rmj_quat_rotate(gizmoRot, vVecs[a]);
            bool active = (m_dragAxis == a || m_hoverAxis == a);
            QColor col = active ? QColor(253, 224, 71) : baseCols[a];
            p.setPen(QPen(col, active ? 3.2 : 2.1));
            QPointF prev;
            bool hasPrev = false;
            QPointF labelPt;
            for (int k = 0; k <= N; ++k) {
                float th = (float)k / (float)N * (2.0f * RMJ_PI);
                rmj_vec3 wpt = rmj_v3_add(origin, rmj_v3_scale(
                    rmj_v3_add(rmj_v3_scale(uW, std::cos(th)), rmj_v3_scale(vW, std::sin(th))),
                    gizmoRadius * 0.92f
                ));
                QPointF cur;
                bool ok = projectWorldToScreen(wpt, vp, cur);
                if (ok && hasPrev) p.drawLine(prev, cur);
                if (k == a * 9 + 4 && ok) labelPt = cur;
                prev = cur;
                hasPrev = ok;
            }
            if (!labelPt.isNull()) p.drawText(labelPt + QPointF(4, -4), names[a]);
        }
        if (m_dragAxis >= 0 && m_dragAxis < 3) {
            QPointF pO;
            if (projectWorldToScreen(origin, vp, pO)) {
                p.setPen(QColor(253, 224, 71));
                p.drawText(pO + QPointF(14, -14), QString("%1 %2°")
                                                      .arg(names[m_dragAxis])
                                                      .arg(m_dragLastDeltaDeg, 0, 'f', 1));
            }
        }
        return;
    }

    QPointF pO;
    if (!projectWorldToScreen(origin, vp, pO)) return;

    /* Planar XY (3), XZ (4), YZ (5) handles in Move mode */
    if (m_gizmoMode == GizmoMode::Move) {
        static const int pairA[3] = {0, 0, 1};
        static const int pairB[3] = {1, 2, 2};
        const QColor planeCols[3] = {QColor(59, 130, 246), QColor(34, 197, 94), QColor(239, 68, 68)};
        float ps = gizmoRadius * 0.34f;
        for (int pIdx = 0; pIdx < 3; ++pIdx) {
            rmj_vec3 da = rmj_v3_scale(dirs[pairA[pIdx]], ps);
            rmj_vec3 db = rmj_v3_scale(dirs[pairB[pIdx]], ps);
            QPointF c0, c1, c2, c3;
            if (projectWorldToScreen(origin, vp, c0) &&
                projectWorldToScreen(rmj_v3_add(origin, da), vp, c1) &&
                projectWorldToScreen(rmj_v3_add(rmj_v3_add(origin, da), db), vp, c2) &&
                projectWorldToScreen(rmj_v3_add(origin, db), vp, c3)) {
                bool pActive = (m_dragAxis == 3 + pIdx || m_hoverAxis == 3 + pIdx);
                QColor fillC = pActive ? QColor(253, 224, 71, 135) : QColor(planeCols[pIdx].red(), planeCols[pIdx].green(), planeCols[pIdx].blue(), 75);
                QColor edgeC = pActive ? QColor(253, 224, 71, 245) : QColor(planeCols[pIdx].red(), planeCols[pIdx].green(), planeCols[pIdx].blue(), 200);
                QPolygonF quad;
                quad << c0 << c1 << c2 << c3;
                p.setBrush(fillC);
                p.setPen(QPen(edgeC, pActive ? 2.0 : 1.2));
                p.drawPolygon(quad);
            }
        }
    }

    for (int a = 0; a < 3; ++a) {
        QPointF pTip;
        if (!projectWorldToScreen(rmj_v3_add(origin, rmj_v3_scale(dirs[a], gizmoRadius)), vp, pTip)) continue;
        bool active = (m_dragAxis == a || m_hoverAxis == a);
        QColor col = active ? QColor(253, 224, 71) : baseCols[a];
        p.setPen(QPen(col, active ? 3.4 : 2.4));
        p.drawLine(pO, pTip);

        p.setBrush(col);
        p.setPen(Qt::NoPen);
        if (m_gizmoMode == GizmoMode::Scale) {
            p.drawRect(QRectF(pTip.x() - 4.5, pTip.y() - 4.5, 9.0, 9.0));
        } else {
            p.drawEllipse(pTip, 5.0, 5.0);
        }
        p.setPen(col);
        p.drawText(pTip + QPointF(7, -4), names[a]);
    }
    p.setBrush(QColor(255, 255, 255));
    p.setPen(QPen(QColor(20, 24, 32), 1.5));
    p.drawEllipse(pO, 4.5, 4.5);
}

int ViewportWidget::hitTestNavGizmo(const QPoint& pt, const rmj_mat4& view) const {
    QPointF center(width() - 48.0, height() - 48.0);
    float bestD = 12.0f;
    int best = -1;
    for (int a = 0; a < 3; ++a) {
        rmj_vec3 vx = rmj_v3(view.m[a * 4 + 0], view.m[a * 4 + 1], view.m[a * 4 + 2]);
        QPointF tip = center + QPointF(vx.x * 22.0, -vx.y * 22.0);
        float d = std::hypot((float)(pt.x() - tip.x()), (float)(pt.y() - tip.y()));
        if (d < bestD) {
            bestD = d;
            best = a;
        }
    }
    return best;
}

void ViewportWidget::drawAxisTriad(QPainter& p, const rmj_mat4& view) {
    QPointF center(width() - 48.0, height() - 48.0);
    p.setPen(QPen(QColor(46, 52, 66, 200), 1.0));
    p.setBrush(QColor(14, 16, 22, 205));
    p.drawEllipse(center, 33.0, 33.0);

    const QColor cols[3] = {QColor(239, 68, 68), QColor(34, 197, 94), QColor(59, 130, 246)};
    const char* labels[3] = {"X", "Y", "Z"};
    int order[3] = {0, 1, 2};
    float zVals[3] = {view.m[2], view.m[6], view.m[10]};
    std::sort(order, order + 3, [&](int a, int b) { return zVals[a] < zVals[b]; });

    QFont af = font();
    af.setPointSize(7);
    af.setBold(true);
    p.setFont(af);

    for (int idx = 0; idx < 3; ++idx) {
        int a = order[idx];
        rmj_vec3 vx = rmj_v3(view.m[a * 4 + 0], view.m[a * 4 + 1], view.m[a * 4 + 2]);
        QPointF tip = center + QPointF(vx.x * 22.0, -vx.y * 22.0);
        bool hovered = (m_hoverNavAxis == a);
        p.setPen(QPen(cols[a], hovered ? 2.6 : 1.8));
        p.drawLine(center, tip);

        p.setPen(QPen(hovered ? QColor(255, 255, 255, 240) : cols[a].darker(130), hovered ? 1.6 : 1.0));
        p.setBrush(hovered ? cols[a].lighter(120) : cols[a]);
        p.drawEllipse(tip, hovered ? 8.5 : 7.2, hovered ? 8.5 : 7.2);
        p.setPen(QColor(250, 252, 255));
        p.drawText(QRectF(tip.x() - 8.0, tip.y() - 8.0, 16.0, 16.0), Qt::AlignCenter, labels[a]);
    }
}

void ViewportWidget::drawHudOverlay(QPainter& p) {
    rmj_engine_stats st = rmj_engine_get_stats(m_engine);
    rmj_vec3 cpos{};
    f32 cyaw = 0.0f, cpitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cpos, &cyaw, &cpitch);

    int topOffset = m_overlayBar ? (m_overlayBar->y() + m_overlayBar->height() + 8) : 12;

    if (m_pieActive) {
        p.setPen(QPen(QColor(43, 182, 115), 2));
        p.setBrush(Qt::NoBrush);
        p.drawRect(rect().adjusted(1, 1, -2, -2));

        QRect pieBadge(width() / 2 - 125, topOffset, 250, 22);
        p.setPen(QPen(QColor(43, 182, 115), 1));
        p.setBrush(QColor(14, 42, 28, 220));
        p.drawRoundedRect(pieBadge, 11, 11);
        p.setPen(QColor(167, 243, 208));
        p.drawText(pieBadge, Qt::AlignCenter, "PIE RUNNING — Stop to Rollback");
    }

    const rmj_map* map = rmj_engine_get_map(m_engine);
    if (m_showHud) {
        const char* modeStr = "Lit PBR";
        if (m_shadingMode == ShadingMode::Wireframe) modeStr = "Wireframe";
        else if (m_shadingMode == ShadingMode::Clay) modeStr = "Geo: Clay";
        else if (m_shadingMode == ShadingMode::Normals) modeStr = "Geo: Normals";
        else if (m_shadingMode == ShadingMode::Slope) modeStr = "Geo: Slope";
        else if (m_shadingMode == ShadingMode::Curvature) modeStr = "Geo: Curvature";
        else if (st.active_mode == RMJ_RENDER_RAYTRACE) modeStr = "Raytrace BVH";
        else if (st.active_mode == RMJ_RENDER_PATHTRACE) modeStr = "Path Trace GI";
        const char* backStr = (st.active_backend == RMJ_BACKEND_VULKAN) ? "Vulkan" : "OpenGL";

        QString l1 = QString("%1 | %2 | %3 FPS (%4ms)")
                         .arg(backStr).arg(modeStr)
                         .arg(st.fps, 0, 'f', 1).arg(st.frame_time_ms, 0, 'f', 1);
        if (m_rtFastPreviewActive) l1 += " [Draft]";
        QString l2 = QString("Vis %1/%2  Bodies %3  PT %4 spp  %5")
                         .arg(st.cull.visible_instances).arg(st.cull.total_instances)
                         .arg(st.physics.body_count).arg(st.pt_samples)
                         .arg(rmj_engine_is_paused(m_engine) ? "EDIT" : "LIVE");

        QFont f = font();
        f.setFamily("Monospace");
        f.setPointSize(8);
        p.setFont(f);
        QFontMetrics fm(f);
        int hudW = RMJ_MAX(fm.horizontalAdvance(l1), fm.horizontalAdvance(l2)) + 24;

        QRect hudRect(10, topOffset, RMJ_MIN(hudW, RMJ_MAX(220, width() - 24)), 44);
        p.setPen(QPen(QColor(42, 47, 58, 215), 1));
        p.setBrush(QColor(13, 15, 20, 215));
        p.drawRoundedRect(hudRect, 5, 5);

        p.setPen(QColor(229, 234, 242));
        p.drawText(hudRect.left() + 10, topOffset + 17, l1);
        p.setPen(rmj_engine_is_paused(m_engine) ? QColor(156, 168, 186) : QColor(74, 222, 128));
        p.drawText(hudRect.left() + 10, topOffset + 35, l2);

        /* Context Hierarchy Breadcrumb Chip */
        if (m_selection.isValid() && map) {
            QString crumb;
            if (m_selection.type == EditorSelType::Entity) {
                int idx = findEntityIndexById(map, m_selection.id);
                if (idx >= 0) {
                    const rmj_map_entity& ent = map->entities[idx];
                    const char* nm = ent.name[0] ? ent.name : "Actor";
                    if (ent.custom_mesh_id > 0U) {
                        const rmj_mesh_asset* cm = rmj_map_find_mesh(map, ent.custom_mesh_id);
                        crumb = QString("Scene > %1 (%2t)").arg(nm).arg(cm ? (cm->index_count / 3U) : 0U);
                    } else {
                        crumb = QString("Scene > %1").arg(nm);
                    }
                }
            } else if (m_selection.type == EditorSelType::Light) {
                crumb = QString("Scene > PointLight_%1").arg(m_selection.id);
            } else if (m_selection.type == EditorSelType::Npc) {
                const rmj_npc* npc = rmj_npc_get(rmj_engine_get_npcs(m_engine), m_selection.id);
                if (npc) crumb = QString("Scene > NPC: %1").arg(npc->name);
            } else if (m_selection.type == EditorSelType::Terrain) {
                crumb = "Scene > Terrain_Heightfield";
            }
            if (!crumb.isEmpty()) {
                QFont bf = font();
                bf.setPointSize(8);
                p.setFont(bf);
                QFontMetrics bfm(bf);
                int cw = RMJ_MIN(width() - 40, bfm.horizontalAdvance(crumb) + 18);
                QRect cRect(10, hudRect.bottom() + 6, cw, 20);
                p.setPen(QPen(QColor(48, 86, 148, 195), 1));
                p.setBrush(QColor(14, 18, 26, 212));
                p.drawRoundedRect(cRect, 4, 4);
                p.setPen(QColor(191, 219, 254));
                p.drawText(cRect, Qt::AlignCenter, bfm.elidedText(crumb, Qt::ElideRight, cw - 12));
            }
        }

        const char* gName = "Select";
        if (m_gizmoMode == GizmoMode::Move) gName = "Move";
        else if (m_gizmoMode == GizmoMode::Rotate) gName = "Rotate";
        else if (m_gizmoMode == GizmoMode::Scale) gName = "Scale";
        const char* spName = (m_gizmoSpace == GizmoSpace::Local) ? "Local" : "World";
        QString hint = QString("%1 · %2  |  RMB Fly · Alt+LMB Orbit · Q/W/E/R Tools · G Space · F Focus · Ctrl+K Search")
                           .arg(gName, spName);
        QFont hf = font();
        hf.setPointSize(8);
        p.setFont(hf);
        QFontMetrics hfm(hf);
        int maxHintW = RMJ_MAX(160, width() - 96);
        QString elidedHint = hfm.elidedText(hint, Qt::ElideRight, maxHintW - 18);
        int pillW = RMJ_MIN(maxHintW, hfm.horizontalAdvance(elidedHint) + 18);
        QRect hintPill(10, height() - 30, pillW, 21);
        p.setPen(QPen(QColor(42, 49, 62, 210), 1));
        p.setBrush(QColor(13, 16, 22, 218));
        p.drawRoundedRect(hintPill, 6, 6);
        p.setPen(QColor(186, 198, 216));
        p.drawText(hintPill, Qt::AlignCenter, elidedHint);

        if (m_hasRayHit) {
            QString rtxt = m_lastRayHit.hit
                ? QString("Ray Hit Body #%1 @ %2m").arg(m_lastRayHit.body_id).arg(m_lastRayHit.distance, 0, 'f', 2)
                : QString("Ray -> Miss");
            int rw = hfm.horizontalAdvance(rtxt) + 16;
            QRect rPill(10, height() - 56, rw, 20);
            p.setPen(QPen(QColor(34, 197, 94, 180), 1));
            p.setBrush(QColor(12, 22, 18, 220));
            p.drawRoundedRect(rPill, 4, 4);
            p.setPen(QColor(110, 231, 183));
            p.drawText(rPill, Qt::AlignCenter, rtxt);
        }

        if (m_driveMode && m_hasVehicle) {
            f32 kmh = std::fabs(m_vehicle.speed_mps) * 3.6f;
            int gear = m_vehicle.gear;
            QString gearStr = (gear < 0) ? "R" : QString::number(gear);
            bool nitro = m_driveKeys[5];
            bool hbrake = m_driveKeys[4];

            QRect dashRect(width() - 216, height() - 96, 204, 84);
            p.setPen(QPen(nitro ? QColor(56, 189, 248, 240) : QColor(59, 130, 246, 210), 1.5));
            p.setBrush(QColor(11, 15, 24, 228));
            p.drawRoundedRect(dashRect, 8, 8);

            QFont sfBig = font();
            sfBig.setFamily("Monospace");
            sfBig.setPointSize(20);
            sfBig.setBold(true);
            p.setFont(sfBig);
            p.setPen(nitro ? QColor(125, 211, 252) : QColor(248, 250, 252));
            p.drawText(QRect(dashRect.left() + 12, dashRect.top() + 8, 92, 34),
                       Qt::AlignLeft | Qt::AlignVCenter, QString::number((int)std::round(kmh)));

            QFont uf = font();
            uf.setPointSize(8);
            uf.setBold(true);
            p.setFont(uf);
            p.setPen(QColor(148, 163, 184));
            p.drawText(QRect(dashRect.left() + 12, dashRect.top() + 42, 60, 14), Qt::AlignLeft, "KM/H");

            QRect gearPill(dashRect.right() - 52, dashRect.top() + 10, 38, 34);
            p.setPen(QPen(QColor(251, 191, 36, 220), 1.2));
            p.setBrush(QColor(30, 36, 48, 220));
            p.drawRoundedRect(gearPill, 6, 6);
            p.setPen(QColor(253, 224, 71));
            p.drawText(gearPill, Qt::AlignCenter, gearStr);

            /* RPM bar */
            f32 rpmNorm = RMJ_CLAMP((m_vehicle.rpm - 800.0f) / 7400.0f, 0.0f, 1.0f);
            QRect rpmBg(dashRect.left() + 12, dashRect.bottom() - 22, 180, 10);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(30, 36, 48));
            p.drawRoundedRect(rpmBg, 4, 4);
            QRect rpmFill(rpmBg.left(), rpmBg.top(), (int)(rpmBg.width() * rpmNorm), rpmBg.height());
            p.setBrush(rpmNorm > 0.82f ? QColor(239, 68, 68) : (nitro ? QColor(56, 189, 248) : QColor(34, 197, 94)));
            p.drawRoundedRect(rpmFill, 4, 4);

            QFont nf = font();
            nf.setPointSize(7);
            nf.setBold(true);
            p.setFont(nf);
            p.setPen(nitro ? QColor(56, 189, 248) : (hbrake ? QColor(248, 113, 113) : QColor(148, 163, 184)));
            QString badge = nitro ? "NITRO BOOST" : (hbrake ? "DRIFT / HANDBRAKE" : "WASD Drive · Space Drift · Shift Nitro · Esc Exit");
            p.drawText(QRect(dashRect.left() + 8, dashRect.top() + 56, 190, 14), Qt::AlignLeft,
                       hfm.elidedText(badge, Qt::ElideRight, 188));
        }

        if (map && map->entity_count == 0U && map->terrain_vert_count == 0U && !m_dragFileHover) {
            QRect heroCard(width() / 2 - 216, height() / 2 - 66, 432, 130);
            p.setPen(QPen(QColor(46, 86, 152, 215), 1.2));
            p.setBrush(QColor(13, 16, 24, 228));
            p.drawRoundedRect(heroCard, 9, 9);

            QIcon cubeIco = rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D, QColor(96, 165, 250), 28);
            cubeIco.paint(&p, QRect(heroCard.left() + 18, heroCard.top() + 20, 32, 32));

            QFont tf = font();
            tf.setPointSize(11);
            tf.setBold(true);
            p.setFont(tf);
            p.setPen(QColor(241, 245, 249));
            p.drawText(heroCard.adjusted(62, 14, -14, -84), Qt::AlignLeft | Qt::AlignVCenter, "Blank Zero-Project Canvas");

            QFont sf = font();
            sf.setPointSize(9);
            p.setFont(sf);
            p.setPen(QColor(148, 163, 184));
            p.drawText(heroCard.adjusted(62, 38, -14, -46), Qt::AlignLeft | Qt::AlignTop | Qt::TextWordWrap,
                       "Drag & drop .obj / .glb / .gltf models here, or launch straight into creation:");
        }
    }

    if (m_dragFileHover) {
        p.setPen(QPen(QColor(59, 130, 246, 240), 3.0, Qt::DashLine));
        p.setBrush(QColor(12, 34, 68, 95));
        p.drawRoundedRect(rect().adjusted(6, 6, -6, -6), 8, 8);

        QRect dPill(width() / 2 - 200, height() / 2 - 20, 400, 40);
        p.setPen(QPen(QColor(59, 130, 246), 1.5));
        p.setBrush(QColor(14, 22, 36, 235));
        p.drawRoundedRect(dPill, 6, 6);
        p.setPen(QColor(219, 234, 254));
        p.drawText(dPill, Qt::AlignCenter, "Drop 3D Mesh (.obj/.glb), Map (.rmjmap), or Content Asset");
    }
}

void ViewportWidget::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);
    QPainter p(this);
    p.fillRect(rect(), QColor(20, 22, 26));

    if (m_shadingMode != ShadingMode::Wireframe && !m_frameImage.isNull()) {
        p.setRenderHint(QPainter::SmoothPixmapTransform, true);
        p.drawImage(rect(), m_frameImage);
    }

    if (!m_engine) return;
    rmj_mat4 view{}, proj{};
    rmj_vec3 camPos{};
    computeCameraMatrices(view, proj, camPos);
    rmj_mat4 vp = rmj_mat4_mul(proj, view);

    p.setRenderHint(QPainter::Antialiasing, true);
    const rmj_map* map = rmj_engine_get_map(m_engine);
    bool emptyCanvas = (map && map->entity_count == 0U && map->terrain_vert_count == 0U);
    if (m_showGrid || emptyCanvas) drawEditorGrid(p, vp, camPos);
    if (m_shadingMode == ShadingMode::Wireframe || m_showBounds) {
        drawWireframeScene(p, vp);
    }
    drawLightMarkers(p, vp);
    drawVfxParticles(p, vp);
    drawSelectionAndGizmo(p, vp, camPos);
    drawAxisTriad(p, view);
    drawHudOverlay(p);
}

void ViewportWidget::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    if (m_overlayBar) {
        m_overlayBar->setGeometry(8, 6, RMJ_MAX(300, width() - 16), 30);
    }
    updateEmptyOverlayVisibility();
    syncEngineSize();
    requestRedraw(2);
}

rmj_key ViewportWidget::mapQtKey(int key) const {
    switch (key) {
        case Qt::Key_W: return RMJ_KEY_W;
        case Qt::Key_A: return RMJ_KEY_A;
        case Qt::Key_S: return RMJ_KEY_S;
        case Qt::Key_D: return RMJ_KEY_D;
        case Qt::Key_Q: return RMJ_KEY_Q;
        case Qt::Key_E: return RMJ_KEY_E;
        case Qt::Key_Shift: return RMJ_KEY_SHIFT;
        case Qt::Key_1: return RMJ_KEY_1;
        case Qt::Key_2: return RMJ_KEY_2;
        case Qt::Key_3: return RMJ_KEY_3;
        default: return RMJ_KEY_NONE;
    }
}

void ViewportWidget::focusOutEvent(QFocusEvent* event) {
    std::memset(&m_input, 0, sizeof(m_input));
    std::memset(m_driveKeys, 0, sizeof(m_driveKeys));
    m_orbitDragging = false;
    m_panDragging = false;
    m_sculptDragging = false;
    m_dragAxis = -1;
    m_dragMoved = false;
    unsetCursor();
    QWidget::focusOutEvent(event);
}

bool ViewportWidget::applyLandscapeBrushAt(const QPoint& pt) {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || !map->terrain.heights || map->terrain.grid_x < 2 || map->terrain.grid_z < 2) return false;

    rmj_mat4 view{}, proj{}; rmj_vec3 camPos{};
    computeCameraMatrices(view, proj, camPos);
    rmj_mat4 invVP = rmj_mat4_inverse(rmj_mat4_mul(proj, view));

    float nx = 2.0f * ((float)pt.x() / (float)RMJ_MAX(1, width())) - 1.0f;
    float ny = 1.0f - 2.0f * ((float)pt.y() / (float)RMJ_MAX(1, height()));
    rmj_vec4 farW = rmj_mat4_mul_v4(invVP, rmj_v4(nx, ny, 1.0f, 1.0f));
    if (std::fabs(farW.w) < 1e-6f) return false;
    rmj_vec3 farP = rmj_v3(farW.x / farW.w, farW.y / farW.w, farW.z / farW.w);
    rmj_vec3 rayDir = rmj_v3_norm(rmj_v3_sub(farP, camPos));

    /* March along camera ray until intersecting terrain heightfield */
    bool hit = false;
    rmj_vec3 hitPt{};
    for (float t = 1.0f; t < 160.0f; t += 0.45f) {
        rmj_vec3 p = rmj_v3_add(camPos, rmj_v3_scale(rayDir, t));
        float th = rmj_map_sample_terrain_height(map, p.x, p.z);
        if (p.y <= th) {
            hitPt = rmj_v3(p.x, th, p.z);
            hit = true;
            break;
        }
    }
    if (!hit) {
        if (std::fabs(rayDir.y) > 1e-4f) {
            float t0 = -camPos.y / rayDir.y;
            if (t0 > 0.5f && t0 < 200.0f) {
                hitPt = rmj_v3_add(camPos, rmj_v3_scale(rayDir, t0));
                hit = true;
            }
        }
    }
    if (!hit) return false;

    u32 gx = map->terrain.grid_x;
    u32 gz = map->terrain.grid_z;
    f32 cs = map->terrain.cell_size;
    f32 ox = map->terrain.origin.x;
    f32 oz = map->terrain.origin.z;
    f32 rad = RMJ_MAX(1.0f, m_brushRadius);
    f32 centerH = rmj_map_sample_terrain_height(map, hitPt.x, hitPt.z);
    std::vector<f32> srcHeights;
    if (m_brushOp == 2 || m_brushOp == 5) {
        srcHeights.assign(map->terrain.heights, map->terrain.heights + (size_t)gx * (size_t)gz);
    }

    for (u32 z = 0; z < gz; ++z) {
        for (u32 x = 0; x < gx; ++x) {
            f32 wx = ox + (f32)x * cs;
            f32 wz = oz + (f32)z * cs;
            f32 d = std::hypot(wx - hitPt.x, wz - hitPt.z);
            if (d > rad) continue;
            f32 falloff = 0.5f * (1.0f + std::cos((d / rad) * RMJ_PI));
            f32& hRef = map->terrain.heights[z * gx + x];
            if (m_brushOp == 0) {
                hRef += m_brushStrength * falloff;
            } else if (m_brushOp == 1) {
                hRef -= m_brushStrength * falloff;
            } else if (m_brushOp == 2) {
                /* Average neighbors from pre-pass snapshot for symmetric smooth */
                const f32* src = srcHeights.data();
                f32 sum = src[z * gx + x];
                int cnt = 1;
                if (x > 0) { sum += src[z * gx + (x - 1)]; ++cnt; }
                if (x + 1 < gx) { sum += src[z * gx + (x + 1)]; ++cnt; }
                if (z > 0) { sum += src[(z - 1) * gx + x]; ++cnt; }
                if (z + 1 < gz) { sum += src[(z + 1) * gx + x]; ++cnt; }
                f32 avg = sum / (f32)cnt;
                hRef += (avg - hRef) * RMJ_CLAMP(m_brushStrength * 1.5f * falloff, 0.0f, 0.9f);
            } else if (m_brushOp == 3) {
                hRef += (centerH - hRef) * RMJ_CLAMP(m_brushStrength * 1.5f * falloff, 0.0f, 0.9f);
            } else if (m_brushOp == 4) {
                const f32 stepH = 1.5f;
                f32 terraced = std::round(hRef / stepH) * stepH;
                hRef += (terraced - hRef) * RMJ_CLAMP(m_brushStrength * 1.25f * falloff, 0.0f, 0.85f);
            } else if (m_brushOp == 5) {
                const f32* src = srcHeights.data();
                f32 hl = src[z * gx + (x > 0 ? x - 1 : x)];
                f32 hr = src[z * gx + (x + 1 < gx ? x + 1 : x)];
                f32 hu = src[(z > 0 ? z - 1 : z) * gx + x];
                f32 hd = src[(z + 1 < gz ? z + 1 : z) * gx + x];
                f32 min_nb = std::min(std::min(hl, hr), std::min(hu, hd));
                f32 avg = (hl + hr + hu + hd) * 0.25f;
                f32 gx_s = (hr - hl) / (2.0f * cs);
                f32 gz_s = (hd - hu) / (2.0f * cs);
                f32 slope = std::hypot(gx_s, gz_s);
                f32 erode = m_brushStrength * RMJ_CLAMP(slope, 0.0f, 2.0f) * falloff * 0.25f;
                f32 dep = RMJ_MAX(0.0f, avg - hRef) * m_brushStrength * falloff * 0.35f;
                if (hRef > min_nb) hRef = hRef - erode + dep;
            }
        }
    }
    rmj_map_rebuild_terrain_mesh(map);
    rmj_engine_mark_scene_dirty(m_engine);
    requestRedraw(2);
    emit terrainSculpted();
    return true;
}

void ViewportWidget::keyPressEvent(QKeyEvent* event) {
    if ((event->modifiers() & Qt::ControlModifier) && event->key() == Qt::Key_Space) {
        emit contentDrawerShortcut();
        return;
    }
    if ((event->modifiers() & Qt::ControlModifier) &&
        (event->key() == Qt::Key_K || event->key() == Qt::Key_P)) {
        emit commandPaletteShortcut();
        return;
    }
    if ((event->modifiers() & Qt::ControlModifier) && event->key() == Qt::Key_D) {
        emit duplicateRequested();
        return;
    }
    if (m_driveMode && m_hasVehicle && !m_input.mouse_right) {
        int ek = event->key();
        if (ek == Qt::Key_Escape) { setDriveMode(false); return; }
        if (ek == Qt::Key_W || ek == Qt::Key_Up)    { m_driveKeys[0] = true; requestRedraw(2); return; }
        if (ek == Qt::Key_S || ek == Qt::Key_Down)  { m_driveKeys[1] = true; requestRedraw(2); return; }
        if (ek == Qt::Key_A || ek == Qt::Key_Left)  { m_driveKeys[2] = true; requestRedraw(2); return; }
        if (ek == Qt::Key_D || ek == Qt::Key_Right) { m_driveKeys[3] = true; requestRedraw(2); return; }
        if (ek == Qt::Key_Space) { m_driveKeys[4] = true; requestRedraw(2); return; }
        if (ek == Qt::Key_Shift) { m_driveKeys[5] = true; requestRedraw(2); return; }
    }
    bool noMods = (event->modifiers() == Qt::NoModifier || event->modifiers() == Qt::KeypadModifier);
    if (!m_input.mouse_right && noMods) {
        if (event->key() == Qt::Key_Q) { setGizmoMode(GizmoMode::Select); emit gizmoModeRequested(GizmoMode::Select); return; }
        if (event->key() == Qt::Key_W) { setGizmoMode(GizmoMode::Move);   emit gizmoModeRequested(GizmoMode::Move);   return; }
        if (event->key() == Qt::Key_E) { setGizmoMode(GizmoMode::Rotate); emit gizmoModeRequested(GizmoMode::Rotate); return; }
        if (event->key() == Qt::Key_R) { setGizmoMode(GizmoMode::Scale);  emit gizmoModeRequested(GizmoMode::Scale);  return; }
        if (event->key() == Qt::Key_G) {
            GizmoSpace nextSpace = (m_gizmoSpace == GizmoSpace::World) ? GizmoSpace::Local : GizmoSpace::World;
            setGizmoSpace(nextSpace);
            emit gizmoSpaceChanged(nextSpace);
            return;
        }
        if (event->key() == Qt::Key_Space) {
            GizmoMode next = GizmoMode::Move;
            if (m_gizmoMode == GizmoMode::Move) next = GizmoMode::Rotate;
            else if (m_gizmoMode == GizmoMode::Rotate) next = GizmoMode::Scale;
            setGizmoMode(next);
            emit gizmoModeRequested(next);
            return;
        }
        if (event->key() == Qt::Key_End) { emit snapFloorRequested(); return; }
        if (event->key() == Qt::Key_F) { focusOnSelection(); return; }
        if (event->key() == Qt::Key_Delete) { emit deleteRequested(); return; }
        if (event->key() == Qt::Key_1) { setShadingMode(ShadingMode::Lit);       emit shadingModeRequested(ShadingMode::Lit); return; }
        if (event->key() == Qt::Key_2) { setShadingMode(ShadingMode::Raytrace);  emit shadingModeRequested(ShadingMode::Raytrace); return; }
        if (event->key() == Qt::Key_3) { setShadingMode(ShadingMode::PathTrace); emit shadingModeRequested(ShadingMode::PathTrace); return; }
        if (event->key() == Qt::Key_4) { setShadingMode(ShadingMode::Clay);      emit shadingModeRequested(ShadingMode::Clay); return; }
        if (event->key() == Qt::Key_5) { setShadingMode(ShadingMode::Normals);   emit shadingModeRequested(ShadingMode::Normals); return; }
        if (event->key() == Qt::Key_6) { setShadingMode(ShadingMode::Slope);     emit shadingModeRequested(ShadingMode::Slope); return; }
        if (event->key() == Qt::Key_7) { setShadingMode(ShadingMode::Curvature); emit shadingModeRequested(ShadingMode::Curvature); return; }
    }

    rmj_key k = mapQtKey(event->key());
    if (k != RMJ_KEY_NONE) {
        m_input.keys[k] = true;
        requestRedraw(2);
    }
    QWidget::keyPressEvent(event);
}

void ViewportWidget::keyReleaseEvent(QKeyEvent* event) {
    if (m_driveMode) {
        int ek = event->key();
        if (ek == Qt::Key_W || ek == Qt::Key_Up)    m_driveKeys[0] = false;
        if (ek == Qt::Key_S || ek == Qt::Key_Down)  m_driveKeys[1] = false;
        if (ek == Qt::Key_A || ek == Qt::Key_Left)  m_driveKeys[2] = false;
        if (ek == Qt::Key_D || ek == Qt::Key_Right) m_driveKeys[3] = false;
        if (ek == Qt::Key_Space) m_driveKeys[4] = false;
        if (ek == Qt::Key_Shift) m_driveKeys[5] = false;
    }
    rmj_key k = mapQtKey(event->key());
    if (k != RMJ_KEY_NONE) m_input.keys[k] = false;
    QWidget::keyReleaseEvent(event);
}

void ViewportWidget::mousePressEvent(QMouseEvent* event) {
    setFocus();
    if (event->button() == Qt::RightButton) {
        m_input.mouse_right = true;
        m_lastMouse = event->pos();
        m_hasLastMouse = true;
    } else if (event->button() == Qt::MiddleButton) {
        m_panDragging = true;
        m_lastMouse = event->pos();
        m_hasLastMouse = true;
        setCursor(Qt::ClosedHandCursor);
    } else if (event->button() == Qt::LeftButton && (event->modifiers() & Qt::AltModifier)) {
        m_orbitDragging = true;
        m_lastMouse = event->pos();
        m_hasLastMouse = true;
        rmj_vec3 pivot{};
        if (!getSelectionOrigin(pivot, nullptr) && m_engine) {
            rmj_vec3 cpos{}; f32 cyaw = 0.0f, cpitch = 0.0f;
            rmj_engine_get_camera(m_engine, &cpos, &cyaw, &cpitch);
            rmj_vec3 fwd = rmj_v3(
                -std::sin(cyaw) * std::cos(cpitch),
                std::sin(cpitch),
                -std::cos(cyaw) * std::cos(cpitch)
            );
            pivot = rmj_v3_add(cpos, rmj_v3_scale(fwd, 5.0f));
        }
        m_orbitPivot = pivot;
        setCursor(Qt::ClosedHandCursor);
    } else if (event->button() == Qt::LeftButton) {
        if (m_editorMode == EditorMode::Landscape) {
            m_sculptDragging = true;
            if (applyLandscapeBrushAt(event->pos())) {
                QWidget::mousePressEvent(event);
                return;
            }
        }
        if (m_engine) {
            rmj_mat4 v{}, pr{}; rmj_vec3 cp{};
            computeCameraMatrices(v, pr, cp);
            int nav = hitTestNavGizmo(event->pos(), v);
            if (nav >= 0) {
                ViewPreset target = (nav == 0) ? ViewPreset::Side : (nav == 1 ? ViewPreset::Top : ViewPreset::Front);
                setViewPreset(target);
                QWidget::mousePressEvent(event);
                return;
            }
        }
        m_input.mouse_left = true;
        int axis = hitTestGizmoAxis(event->pos());
        if (axis >= 0 && m_selection.isValid()) {
            m_dragAxis = axis;
            m_dragMoved = false;
            m_dragStartMouse = event->pos();
            m_dragLastDeltaDeg = 0.0f;
            rmj_map* map = rmj_engine_get_map(m_engine);
            if (m_selection.type == EditorSelType::Entity) {
                int idx = findEntityIndexById(map, m_selection.id);
                if (idx >= 0) m_dragEntitySnap = snapshotFromEntity(map->entities[idx]);
                else m_dragAxis = -1;
            } else if (m_selection.type == EditorSelType::Light) {
                if (map && m_selection.id < map->light_count) m_dragLightSnap = map->lights[m_selection.id];
                else m_dragAxis = -1;
            } else if (m_selection.type == EditorSelType::Npc) {
                rmj_npc* npc = rmj_npc_get(rmj_engine_get_npcs(m_engine), m_selection.id);
                if (npc) { m_dragNpcStartPos = npc->pos; m_dragNpcStartYaw = npc->yaw_rad; }
                else m_dragAxis = -1;
            }
            if (m_dragAxis >= 0) setCursor(Qt::SizeAllCursor);
        } else {
            EditorSelection picked = pickActorAtScreen(event->pos());
            m_selection = picked;
            emit selectionPicked(picked);
            update();
        }
    }
    QWidget::mousePressEvent(event);
}

void ViewportWidget::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() == Qt::RightButton) {
        m_input.mouse_right = false;
        m_hasLastMouse = false;
    } else if (event->button() == Qt::MiddleButton) {
        m_panDragging = false;
        m_hasLastMouse = false;
        unsetCursor();
    } else if (event->button() == Qt::LeftButton) {
        m_input.mouse_left = false;
        m_sculptDragging = false;
        if (m_orbitDragging) {
            m_orbitDragging = false;
            m_hasLastMouse = false;
            unsetCursor();
        }
        if (m_dragAxis >= 0 && m_selection.isValid()) {
            if (m_dragMoved) {
                rmj_map* map = rmj_engine_get_map(m_engine);
                if (m_selection.type == EditorSelType::Entity) {
                    int idx = findEntityIndexById(map, m_selection.id);
                    if (idx >= 0) {
                        emit entityTransformCommitted(m_selection.id, m_dragEntitySnap, snapshotFromEntity(map->entities[idx]));
                    }
                } else if (m_selection.type == EditorSelType::Light) {
                    if (map && m_selection.id < map->light_count) {
                        emit lightMovedCommitted(m_selection.id, m_dragLightSnap, map->lights[m_selection.id]);
                    }
                } else if (m_selection.type == EditorSelType::Npc) {
                    rmj_npc* npc = rmj_npc_get(rmj_engine_get_npcs(m_engine), m_selection.id);
                    if (npc) {
                        emit npcMovedCommitted(m_selection.id, m_dragNpcStartPos, m_dragNpcStartYaw, npc->pos, npc->yaw_rad);
                    }
                }
            }
            m_dragAxis = -1;
            m_dragMoved = false;
            unsetCursor();
            update();
        }
    }
    QWidget::mouseReleaseEvent(event);
}

void ViewportWidget::mouseMoveEvent(QMouseEvent* event) {
    if (m_sculptDragging && (event->buttons() & Qt::LeftButton)) {
        applyLandscapeBrushAt(event->pos());
    } else if (m_orbitDragging && m_hasLastMouse && m_engine) {
        QPoint delta = event->pos() - m_lastMouse;
        m_lastMouse = event->pos();
        rmj_vec3 cam{};
        f32 yaw = 0.0f, pitch = 0.0f;
        rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
        f32 dist = RMJ_CLAMP(rmj_v3_len(rmj_v3_sub(m_orbitPivot, cam)), 1.0f, 120.0f);
        yaw -= (float)delta.x() * 0.0065f;
        pitch = RMJ_CLAMP(pitch - (float)delta.y() * 0.0065f, -1.45f, 1.45f);
        rmj_vec3 fwd = {
            -std::sin(yaw) * std::cos(pitch),
            std::sin(pitch),
            -std::cos(yaw) * std::cos(pitch)
        };
        rmj_vec3 nextCam = rmj_v3_sub(m_orbitPivot, rmj_v3_scale(fwd, dist));
        rmj_engine_set_camera(m_engine, nextCam, yaw, pitch);
        requestRedraw(1);
    } else if (m_panDragging && m_hasLastMouse && m_engine) {
        QPoint delta = event->pos() - m_lastMouse;
        m_lastMouse = event->pos();
        rmj_vec3 cam{};
        f32 yaw = 0.0f, pitch = 0.0f;
        rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
        rmj_vec3 fwd = rmj_v3_norm(rmj_v3(
            -std::sin(yaw) * std::cos(pitch),
            std::sin(pitch),
            -std::cos(yaw) * std::cos(pitch)
        ));
        rmj_vec3 right = rmj_v3_norm(rmj_v3_cross(fwd, rmj_v3(0, 1, 0)));
        rmj_vec3 up = rmj_v3_cross(right, fwd);
        float panScale = 0.015f * m_camSpeedMult;
        cam = rmj_v3_add(cam, rmj_v3_scale(right, -(float)delta.x() * panScale));
        cam = rmj_v3_add(cam, rmj_v3_scale(up,     (float)delta.y() * panScale));
        rmj_engine_set_camera(m_engine, cam, yaw, pitch);
        requestRedraw(1);
    } else if (m_input.mouse_right && m_hasLastMouse) {
        QPoint delta = event->pos() - m_lastMouse;
        m_input.mouse_dx += (float)delta.x();
        m_input.mouse_dy += (float)delta.y();
        m_lastMouse = event->pos();
        requestRedraw(1);
    } else if (m_dragAxis >= 0 && m_selection.isValid()) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);

        rmj_quat snapRot = rmj_quat_identity();
        if (m_gizmoSpace == GizmoSpace::Local || m_gizmoMode == GizmoMode::Scale) {
            if (m_selection.type == EditorSelType::Entity) snapRot = m_dragEntitySnap.rot;
            else if (m_selection.type == EditorSelType::Npc) snapRot = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), m_dragNpcStartYaw);
        }
        const rmj_vec3 dirs[3] = {
            rmj_quat_rotate(snapRot, rmj_v3(1, 0, 0)),
            rmj_quat_rotate(snapRot, rmj_v3(0, 1, 0)),
            rmj_quat_rotate(snapRot, rmj_v3(0, 0, 1))
        };

        if (m_gizmoMode == GizmoMode::Rotate && m_selection.type == EditorSelType::Entity && m_dragAxis < 3) {
            int idx = findEntityIndexById(map, m_selection.id);
            if (idx >= 0) {
                float dx = (float)(event->pos().x() - m_dragStartMouse.x());
                float dy = (float)(event->pos().y() - m_dragStartMouse.y());
                float deg = (dx - dy * 0.6f) * 0.65f;
                if (m_gridSnap) {
                    deg = std::round(deg / m_snapRotStepDeg) * m_snapRotStepDeg;
                }
                m_dragLastDeltaDeg = deg;
                rmj_quat dq = rmj_quat_from_axis_angle(dirs[m_dragAxis], deg * (RMJ_PI / 180.0f));
                map->entities[idx].rot = rmj_quat_norm(rmj_quat_mul(dq, m_dragEntitySnap.rot));
                rmj_map_sync_entity_to_physics_ex(map, &map->entities[idx], phys);
                rmj_engine_mark_scene_dirty(m_engine);
                m_dragMoved = true;
                emit actorDragging(m_selection);
                requestRedraw(1);
            }
        } else if (m_gizmoMode == GizmoMode::Rotate && m_selection.type == EditorSelType::Npc && m_dragAxis == 1) {
            rmj_npc* npc = rmj_npc_get(rmj_engine_get_npcs(m_engine), m_selection.id);
            if (npc) {
                float deg = (float)(event->pos().x() - m_dragStartMouse.x()) * 0.65f;
                if (m_gridSnap) deg = std::round(deg / m_snapRotStepDeg) * m_snapRotStepDeg;
                m_dragLastDeltaDeg = deg;
                npc->yaw_rad = m_dragNpcStartYaw + deg * (RMJ_PI / 180.0f);
                rmj_npc_sync_pose(npc, phys);
                rmj_engine_mark_scene_dirty(m_engine);
                m_dragMoved = true;
                emit actorDragging(m_selection);
                requestRedraw(1);
            }
        } else {
            rmj_vec3 startPos = m_dragEntitySnap.pos;
            if (m_selection.type == EditorSelType::Light) startPos = m_dragLightSnap.pos;
            else if (m_selection.type == EditorSelType::Npc) startPos = m_dragNpcStartPos;

            rmj_mat4 view{}, proj{};
            rmj_vec3 camPos{};
            computeCameraMatrices(view, proj, camPos);
            rmj_mat4 vp = rmj_mat4_mul(proj, view);

            if (m_gizmoMode == GizmoMode::Move && m_dragAxis >= 3 && m_dragAxis <= 5) {
                /* Planar XY (3), XZ (4), YZ (5) 2D Jacobian drag solve */
                static const int pairA[3] = {0, 0, 1};
                static const int pairB[3] = {1, 2, 2};
                int pIdx = m_dragAxis - 3;
                rmj_vec3 dirA = dirs[pairA[pIdx]];
                rmj_vec3 dirB = dirs[pairB[pIdx]];
                QPointF s0, sA, sB;
                if (projectWorldToScreen(startPos, vp, s0) &&
                    projectWorldToScreen(rmj_v3_add(startPos, dirA), vp, sA) &&
                    projectWorldToScreen(rmj_v3_add(startPos, dirB), vp, sB)) {
                    QPointF va = sA - s0;
                    QPointF vb = sB - s0;
                    double det = va.x() * vb.y() - va.y() * vb.x();
                    if (std::fabs(det) > 16.0) {
                        QPointF md = QPointF(event->pos() - m_dragStartMouse);
                        float dA = (float)((md.x() * vb.y() - md.y() * vb.x()) / det);
                        float dB = (float)((va.x() * md.y() - va.y() * md.x()) / det);
                        dA = RMJ_CLAMP(dA, -250.0f, 250.0f);
                        dB = RMJ_CLAMP(dB, -250.0f, 250.0f);
                        if (m_gridSnap) {
                            dA = std::round(dA / m_snapMoveStep) * m_snapMoveStep;
                            dB = std::round(dB / m_snapMoveStep) * m_snapMoveStep;
                        }
                        rmj_vec3 newPos = rmj_v3_add(startPos, rmj_v3_add(rmj_v3_scale(dirA, dA), rmj_v3_scale(dirB, dB)));
                        if (m_selection.type == EditorSelType::Entity) {
                            int idx = findEntityIndexById(map, m_selection.id);
                            if (idx >= 0) {
                                map->entities[idx].pos = newPos;
                                rmj_map_sync_entity_to_physics_ex(map, &map->entities[idx], phys);
                            }
                        } else if (m_selection.type == EditorSelType::Light) {
                            if (map && m_selection.id < map->light_count) map->lights[m_selection.id].pos = newPos;
                        } else if (m_selection.type == EditorSelType::Npc) {
                            rmj_npc* npc = rmj_npc_get(rmj_engine_get_npcs(m_engine), m_selection.id);
                            if (npc) {
                                rmj_vec3 delta = rmj_v3_sub(newPos, npc->pos);
                                npc->pos = newPos;
                                npc->patrol_a = rmj_v3_add(npc->patrol_a, delta);
                                npc->patrol_b = rmj_v3_add(npc->patrol_b, delta);
                                rmj_npc_sync_pose(npc, phys);
                            }
                        }
                        rmj_engine_mark_scene_dirty(m_engine);
                        m_dragMoved = true;
                        emit actorDragging(m_selection);
                        requestRedraw(1);
                    }
                }
            } else if (m_dragAxis < 3) {
                QPointF s0, s1;
                if (projectWorldToScreen(startPos, vp, s0) &&
                    projectWorldToScreen(rmj_v3_add(startPos, dirs[m_dragAxis]), vp, s1)) {
                    QPointF axis2D = s1 - s0;
                    float axisPx = std::sqrt((float)(axis2D.x() * axis2D.x() + axis2D.y() * axis2D.y()));
                    float minPx = (m_gizmoMode == GizmoMode::Scale) ? 12.0f : 4.0f;
                    if (axisPx > minPx) {
                        QPointF mouseDelta = QPointF(event->pos() - m_dragStartMouse);
                        float worldDelta = (float)((mouseDelta.x() * axis2D.x() + mouseDelta.y() * axis2D.y()) / (axisPx * axisPx));
                        worldDelta = RMJ_CLAMP(worldDelta, m_gizmoMode == GizmoMode::Scale ? -25.0f : -250.0f,
                                                            m_gizmoMode == GizmoMode::Scale ?  25.0f :  250.0f);
                        if (m_gridSnap) {
                            float step = (m_gizmoMode == GizmoMode::Scale) ? m_snapScaleStep : m_snapMoveStep;
                            worldDelta = std::round(worldDelta / step) * step;
                        }
                        if (m_selection.type == EditorSelType::Entity) {
                            int idx = findEntityIndexById(map, m_selection.id);
                            if (idx >= 0) {
                                rmj_map_entity& ent = map->entities[idx];
                                if (m_gizmoMode == GizmoMode::Move) {
                                    ent.pos = rmj_v3_add(startPos, rmj_v3_scale(dirs[m_dragAxis], worldDelta));
                                } else if (m_gizmoMode == GizmoMode::Scale) {
                                    rmj_vec3 sc = m_dragEntitySnap.scale;
                                    float* c = &sc.x;
                                    c[m_dragAxis] = RMJ_CLAMP(c[m_dragAxis] + worldDelta, 0.1f, 200.0f);
                                    ent.scale = sc;
                                }
                                rmj_map_sync_entity_to_physics_ex(map, &ent, phys);
                            }
                        } else if (m_selection.type == EditorSelType::Light && m_gizmoMode == GizmoMode::Move) {
                            if (map && m_selection.id < map->light_count) {
                                map->lights[m_selection.id].pos = rmj_v3_add(startPos, rmj_v3_scale(dirs[m_dragAxis], worldDelta));
                            }
                        } else if (m_selection.type == EditorSelType::Npc && m_gizmoMode == GizmoMode::Move) {
                            rmj_npc* npc = rmj_npc_get(rmj_engine_get_npcs(m_engine), m_selection.id);
                            if (npc) {
                                rmj_vec3 newPos = rmj_v3_add(startPos, rmj_v3_scale(dirs[m_dragAxis], worldDelta));
                                rmj_vec3 delta = rmj_v3_sub(newPos, npc->pos);
                                npc->pos = newPos;
                                npc->patrol_a = rmj_v3_add(npc->patrol_a, delta);
                                npc->patrol_b = rmj_v3_add(npc->patrol_b, delta);
                                rmj_npc_sync_pose(npc, phys);
                            }
                        }
                        rmj_engine_mark_scene_dirty(m_engine);
                        m_dragMoved = true;
                        emit actorDragging(m_selection);
                        requestRedraw(1);
                    }
                }
            }
        }
    } else {
        int nh = -1;
        if (m_engine) {
            rmj_mat4 v{}, pr{}; rmj_vec3 cp{};
            computeCameraMatrices(v, pr, cp);
            nh = hitTestNavGizmo(event->pos(), v);
        }
        int h = (nh >= 0) ? -1 : hitTestGizmoAxis(event->pos());
        if (h != m_hoverAxis || nh != m_hoverNavAxis) {
            m_hoverAxis = h;
            m_hoverNavAxis = nh;
            if (h >= 0 || nh >= 0) setCursor(Qt::PointingHandCursor);
            else unsetCursor();
            update();
        }
    }
    QWidget::mouseMoveEvent(event);
}

void ViewportWidget::wheelEvent(QWheelEvent* event) {
    if (!m_engine) return;
    rmj_vec3 cam{};
    f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
    rmj_vec3 fwd = rmj_v3_norm(rmj_v3(
        -std::sin(yaw) * std::cos(pitch),
        std::sin(pitch),
        -std::cos(yaw) * std::cos(pitch)
    ));
    float step = (float)event->angleDelta().y() * 0.01f * m_camSpeedMult;
    cam = rmj_v3_add(cam, rmj_v3_scale(fwd, step));
    rmj_engine_set_camera(m_engine, cam, yaw, pitch);
    requestRedraw(2);
    event->accept();
}

void ViewportWidget::dragEnterEvent(QDragEnterEvent* event) {
    if (event->mimeData() && event->mimeData()->hasFormat("application/x-ramanuj-asset")) {
        m_dragFileHover = true;
        event->acceptProposedAction();
        update();
        return;
    }
    if (event->mimeData() && event->mimeData()->hasUrls()) {
        for (const QUrl& u : event->mimeData()->urls()) {
            QString lp = u.toLocalFile();
            if (lp.endsWith(".obj", Qt::CaseInsensitive) ||
                lp.endsWith(".glb", Qt::CaseInsensitive) ||
                lp.endsWith(".gltf", Qt::CaseInsensitive) ||
                lp.endsWith(".rmjmap", Qt::CaseInsensitive)) {
                m_dragFileHover = true;
                event->acceptProposedAction();
                update();
                return;
            }
        }
    }
}

void ViewportWidget::dragLeaveEvent(QDragLeaveEvent* event) {
    Q_UNUSED(event);
    m_dragFileHover = false;
    update();
}

void ViewportWidget::dropEvent(QDropEvent* event) {
    m_dragFileHover = false;
    update();
    if (!event->mimeData()) return;
    if (event->mimeData()->hasFormat("application/x-ramanuj-asset")) {
        QString tok = QString::fromUtf8(event->mimeData()->data("application/x-ramanuj-asset"));
        if (!tok.isEmpty()) {
            emit contentAssetDropped(tok, event->position().toPoint());
            event->acceptProposedAction();
            return;
        }
    }
    if (!event->mimeData()->hasUrls()) return;
    for (const QUrl& u : event->mimeData()->urls()) {
        QString lp = u.toLocalFile();
        if (!lp.isEmpty()) {
            emit fileDropped(lp);
            event->acceptProposedAction();
            return;
        }
    }
}
