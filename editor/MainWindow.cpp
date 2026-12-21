#include "MainWindow.hpp"
#include "BrandAssets.hpp"
#include "CodePanel.hpp"
#include "CommandPalette.hpp"
#include "ImportAssetDialog.hpp"
#include "MaterialGraphPanel.hpp"
#include "MeshMakerPanel.hpp"
#include "CharacterRigPanel.hpp"
#include "SimulationPanel.hpp"
#include "StudioIcons.hpp"
#include "StudioWidgets.hpp"
#include "TourOverlay.hpp"
#include "ParticleFxPanel.hpp"
#include "ZeroProjectDialog.hpp"
#include "ramanuj/world/terrain.h"

#include <QAction>
#include <QApplication>
#include <QColorDialog>
#include <QDir>
#include <QDockWidget>
#include <QDialog>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHash>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QKeySequence>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QMimeData>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QResizeEvent>
#include <QScrollArea>
#include <QScrollBar>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSplitter>
#include <QStatusBar>
#include <QTextEdit>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

class ContentAssetListWidget : public QListWidget {
public:
    explicit ContentAssetListWidget(QWidget* parent = nullptr) : QListWidget(parent) {
        setDragEnabled(true);
        setDragDropMode(QAbstractItemView::DragOnly);
    }

protected:
    QMimeData* mimeData(const QList<QListWidgetItem*>& items) const override {
        QMimeData* md = QListWidget::mimeData(items);
        if (!md) md = new QMimeData();
        if (!items.isEmpty() && items.first()->data(Qt::UserRole).isValid()) {
            md->setData("application/x-ramanuj-asset",
                        items.first()->data(Qt::UserRole).toString().toUtf8());
        }
        return md;
    }
};

struct ScopedUiLock {
    int& depth;
    explicit ScopedUiLock(int& d) : depth(d) { ++depth; }
    ~ScopedUiLock() { --depth; }
};

struct PlacePresetDef {
    const char* id;
    const char* category;
    const char* label;
    const char* desc;
};

static const PlacePresetDef kPlacePresets[] = {
    {"cube",        "Basic Shapes",    "Static Cube",          "Textured architectural block (Static)"},
    {"sphere",      "Basic Shapes",    "Static Sphere",        "Smooth PBR UV sphere (Static)"},
    {"capsule",     "Basic Shapes",    "Capsule Primitive",    "Humanoid / collision capsule"},
    {"biped",       "Basic Shapes",    "Skinned Biped Mesh",   "7-bone articulated biped mesh (Static)"},
    {"plane",       "Basic Shapes",    "Floor Plane Slab",     "Flat 10x10m ground plane slab"},
    {"beacon",      "Lights",          "Emissive Beacon",      "HDR glowing studio panel"},
    {"light_warm",  "Lights",          "Point Light (Warm)",   "36lm warm indoor tungsten light"},
    {"light_cool",  "Lights",          "Point Light (Cool)",   "28lm cool rim/fill point light"},
    {"crate_dyn",   "Physics Props",   "Dynamic Crate",        "2.5kg falling physics rigid box"},
    {"chrome_dyn",  "Physics Props",   "Chrome Orb (Dyn)",     "8.0kg reflective rolling metallic sphere"},
    {"car_sports",  "Vehicles & Stunts","Sports Car (Drivable)","4-wheel suspension RWD/nitro car"},
    {"car_truck",   "Vehicles & Stunts","Offroad 4x4 Truck",    "Lifted 4WD suspension offroad vehicle"},
    {"ramp",        "Vehicles & Stunts","Stunt Jump Ramp",      "Inclined jump launch ramp prefab"},
    {"bridge",      "Vehicles & Stunts","Truss Bridge Span",    "Arch truss roadway bridge deck"},
    {"tower",       "Nature & Props",  "Watchtower Spire",     "Landmark lookout / beacon spire"},
    {"tree_pine",   "Nature & Props",  "Pine Conifer Tree",    "Procedural multi-tier conifer tree"},
    {"tree_oak",    "Nature & Props",  "Broadleaf Oak Tree",   "Branching broadleaf canopy tree"},
    {"boulder",     "Nature & Props",  "Faceted Boulder",      "Natural hillside rock outcrop"},
    {"npc_guard",   "AI & Pawns",      "AI Guard NPC",         "Multi-layer LOD patrol Guard"},
    {"npc_raider",  "AI & Pawns",      "AI Raider NPC",        "Hostile Raider AI agent"},
    {"npc_civ",     "AI & Pawns",      "AI Civilian NPC",      "Neutral town artisan AI"}
};

struct MaterialPresetDef {
    const char* name;
    rmj_vec3 albedo;
    f32 roughness;
    f32 metallic;
    rmj_vec3 emission;
    f32 ior;
};

static const MaterialPresetDef kMaterialPresets[] = {
    {"M_ObsidianSlate",   {0.20f, 0.22f, 0.26f}, 0.72f, 0.08f, {0.0f, 0.0f, 0.0f}, 1.50f},
    {"M_BrushedSteel",    {0.78f, 0.80f, 0.84f}, 0.28f, 0.92f, {0.0f, 0.0f, 0.0f}, 2.40f},
    {"M_ChromeMirror",    {0.94f, 0.95f, 0.97f}, 0.06f, 0.99f, {0.0f, 0.0f, 0.0f}, 2.60f},
    {"M_MatteCrimson",    {0.82f, 0.16f, 0.14f}, 0.58f, 0.04f, {0.0f, 0.0f, 0.0f}, 1.50f},
    {"M_AnodizedTeal",    {0.14f, 0.72f, 0.68f}, 0.30f, 0.35f, {0.0f, 0.0f, 0.0f}, 1.55f},
    {"M_BurnishedGold",   {0.95f, 0.75f, 0.25f}, 0.20f, 0.94f, {0.0f, 0.0f, 0.0f}, 2.50f},
    {"M_NeonCyanHDR",     {0.20f, 0.90f, 1.00f}, 0.18f, 0.00f, {1.2f, 5.5f, 6.8f}, 1.50f},
    {"M_StudioWarmHDR",   {1.00f, 0.92f, 0.80f}, 0.20f, 0.00f, {5.5f, 4.8f, 3.6f}, 1.50f}
};

const char* factionName(rmj_npc_faction f) {
    switch (f) {
        case RMJ_FACTION_GUARD:    return "Guard";
        case RMJ_FACTION_RAIDER:   return "Raider";
        case RMJ_FACTION_CIVILIAN: return "Civilian";
        case RMJ_FACTION_PLAYER:   return "Player";
        default:                   return "Neutral";
    }
}

const char* lodName(rmj_npc_lod lod) {
    switch (lod) {
        case RMJ_NPC_LOD0_FULL:    return "LOD0 Full";
        case RMJ_NPC_LOD1_REDUCED: return "LOD1 Red";
        default:                   return "LOD2 Macro";
    }
}

const char* goalName(rmj_npc_goal g) {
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

const char* meshKindLabel(rmj_entity_mesh_kind k) {
    switch (k) {
        case RMJ_MESH_CUBE:          return "StaticMesh (Cube)";
        case RMJ_MESH_SPHERE:        return "StaticMesh (Sphere)";
        case RMJ_MESH_CAPSULE:       return "StaticMesh (Capsule)";
        case RMJ_MESH_PLANE:         return "StaticMesh (Plane)";
        case RMJ_MESH_BIPED_SKINNED: return "SkinnedMesh (Biped)";
        default:                     return "TerrainMesh";
    }
}

rmj_quat eulerDegToQuat(double yawDeg, double pitchDeg, double rollDeg) {
    constexpr float d2r = RMJ_PI / 180.0f;
    rmj_quat qy = rmj_quat_from_axis_angle(rmj_v3(0, 1, 0), (float)yawDeg * d2r);
    rmj_quat qx = rmj_quat_from_axis_angle(rmj_v3(1, 0, 0), (float)pitchDeg * d2r);
    rmj_quat qz = rmj_quat_from_axis_angle(rmj_v3(0, 0, 1), (float)rollDeg * d2r);
    return rmj_quat_norm(rmj_quat_mul(qy, rmj_quat_mul(qx, qz)));
}

void quatToEulerDeg(rmj_quat q, double& outYaw, double& outPitch, double& outRoll) {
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

QDoubleSpinBox* makeAxisSpin(QWidget* parent, const char* axisObjName, double lo, double hi, double step) {
    auto* s = new rmj_ui::ScrubDoubleSpinBox(parent);
    if (axisObjName) s->setObjectName(axisObjName);
    s->setRange(lo, hi);
    s->setSingleStep(step);
    s->setDecimals(2);
    s->setMinimumWidth(42);
    s->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    s->setKeyboardTracking(false);
    s->setButtonSymbols(QAbstractSpinBox::NoButtons);
    return s;
}

QLabel* makeAxisTag(QWidget* parent, const char* letter, const char* objName) {
    auto* lbl = new QLabel(letter, parent);
    lbl->setObjectName(objName);
    lbl->setAlignment(Qt::AlignCenter);
    lbl->setFixedSize(16, 20);
    return lbl;
}

QIcon makePlaceCategoryIcon(const char* category, const char* presetId) {
    QPixmap pm(28, 28);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing, true);

    QColor bg(40, 52, 74);
    QColor fg(125, 190, 255);
    QString glyph = "M";
    if (std::strcmp(category, "Lights") == 0) {
        bg = QColor(68, 52, 26);
        fg = QColor(251, 191, 36);
        glyph = "L";
    } else if (std::strcmp(category, "Physics Props") == 0) {
        bg = QColor(24, 58, 44);
        fg = QColor(52, 211, 153);
        glyph = "P";
    } else if (std::strcmp(category, "Vehicles & Stunts") == 0) {
        bg = QColor(68, 28, 36);
        fg = QColor(248, 113, 113);
        glyph = "CAR";
    } else if (std::strcmp(category, "Nature & Props") == 0) {
        bg = QColor(22, 54, 34);
        fg = QColor(74, 222, 128);
        glyph = "ENV";
    } else if (std::strcmp(category, "AI & Pawns") == 0) {
        bg = QColor(52, 34, 72);
        fg = QColor(192, 132, 252);
        glyph = "AI";
    } else if (std::strcmp(presetId, "biped") == 0) {
        bg = QColor(36, 56, 72);
        fg = QColor(56, 189, 248);
        glyph = "SK";
    }

    p.setPen(QPen(fg.darker(130), 1.2));
    p.setBrush(bg);
    p.drawRoundedRect(QRectF(1.5, 1.5, 25.0, 25.0), 5.0, 5.0);

    QFont f = p.font();
    f.setBold(true);
    f.setPointSize(std::strlen(glyph.toUtf8().constData()) > 1 ? 8 : 10);
    p.setFont(f);
    p.setPen(fg);
    p.drawText(QRectF(1.5, 1.5, 25.0, 25.0), Qt::AlignCenter, glyph);
    return QIcon(pm);
}

QWidget* makeCollapsibleSection(QWidget* parent, const QString& title, QFormLayout** outForm, bool expanded = true) {
    auto* frame = new QFrame(parent);
    frame->setObjectName("ueSection");
    auto* vbox = new QVBoxLayout(frame);
    vbox->setContentsMargins(0, 0, 0, 0);
    vbox->setSpacing(0);

    auto* toggle = new QToolButton(frame);
    toggle->setObjectName("sectionToggle");
    toggle->setText((expanded ? "▼  " : "▶  ") + title);
    toggle->setCheckable(true);
    toggle->setChecked(expanded);
    toggle->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    vbox->addWidget(toggle);

    auto* body = new QWidget(frame);
    body->setVisible(expanded);
    auto* form = new QFormLayout(body);
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    form->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    form->setContentsMargins(9, 8, 9, 8);
    form->setHorizontalSpacing(8);
    form->setVerticalSpacing(6);
    vbox->addWidget(body);

    QObject::connect(toggle, &QToolButton::toggled, body, [toggle, body, title](bool on) {
        body->setVisible(on);
        toggle->setText((on ? "▼  " : "▶  ") + title);
    });

    if (outForm) *outForm = form;
    return frame;
}

} // namespace

MainWindow::MainWindow(rmj_engine* engine, QWidget* parent)
    : QMainWindow(parent), m_engine(engine) {
    setWindowTitle("Ramanuj Studio — UE5 C11 / Vulkan / HDR PBR Architecture");
    resize(1640, 960);

    m_undoStack = new QUndoStack(this);
    QIcon brandIcon = rmj_ui::buildMonogramIcon();
    if (!brandIcon.isNull()) setWindowIcon(brandIcon);

    m_workspaceTabs = new QTabWidget(this);
    m_workspaceTabs->setDocumentMode(true);
    setCentralWidget(m_workspaceTabs);

    m_levelWindow = new QMainWindow(m_workspaceTabs);
    m_levelWindow->setWindowFlags(Qt::Widget);
    m_levelWindow->setDockNestingEnabled(true);
    m_workspaceTabs->addTab(m_levelWindow, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Level, QColor(147, 197, 253)), "Level Editor");

    m_viewport = new ViewportWidget(m_engine, m_levelWindow);
    m_levelWindow->setCentralWidget(m_viewport);

    connect(m_workspaceTabs, &QTabWidget::currentChanged, this, [this](int idx) {
        if (idx == 2 && m_materialGraphPanel) m_materialGraphPanel->refreshSlots();
        if (idx == 6 && m_simPanel) m_simPanel->refreshEntityCombos();
        if (m_editorModeCombo) {
            const QSignalBlocker b(m_editorModeCombo);
            if (idx == 1) m_editorModeCombo->setCurrentIndex(2);
            else if (idx == 6) m_editorModeCombo->setCurrentIndex(3);
            else if (idx == 0 && m_viewport) {
                m_editorModeCombo->setCurrentIndex(
                    m_viewport->editorMode() == ViewportWidget::EditorMode::Landscape ? 1 : 0);
            }
        }
    });

    connect(m_undoStack, &QUndoStack::indexChanged, this, [this](int) {
        if (m_viewport) m_viewport->requestRedraw(2);
    });
    connect(m_viewport, &ViewportWidget::frameStepped, this, &MainWindow::onFrameStepped);
    connect(m_viewport, &ViewportWidget::selectionPicked, this, &MainWindow::onViewportSelectionPicked);
    connect(m_viewport, &ViewportWidget::actorDragging, this, &MainWindow::onViewportActorDragging);
    connect(m_viewport, &ViewportWidget::fileDropped, this, &MainWindow::onViewportFileDropped);
    connect(m_viewport, &ViewportWidget::contentAssetDropped, this, &MainWindow::onContentAssetDropped);
    connect(m_viewport, &ViewportWidget::importRequested, this, &MainWindow::onImportCustomMesh);
    connect(m_viewport, &ViewportWidget::projectHubRequested, this, &MainWindow::onOpenProjectHub);
    connect(m_viewport, &ViewportWidget::quickSpawnRequested, this, &MainWindow::onPlacePresetActor);
    connect(m_viewport, &ViewportWidget::entityTransformCommitted, this, &MainWindow::onEntityTransformCommitted);
    connect(m_viewport, &ViewportWidget::lightMovedCommitted, this, &MainWindow::onLightMovedCommitted);
    connect(m_viewport, &ViewportWidget::npcMovedCommitted, this, &MainWindow::onNpcMovedCommitted);
    connect(m_viewport, &ViewportWidget::deleteRequested, this, &MainWindow::onDeleteSelected);
    connect(m_viewport, &ViewportWidget::duplicateRequested, this, &MainWindow::onDuplicateSelected);
    connect(m_viewport, &ViewportWidget::snapFloorRequested, this, &MainWindow::onSnapSelectedToFloor);
    connect(m_viewport, &ViewportWidget::terrainSculpted, this, [this]() {
        populateInspectorForSelection();
        refreshLightingAndHdrStats();
    });
    connect(m_viewport, &ViewportWidget::contentDrawerShortcut, this, &MainWindow::onToggleContentDrawer);
    connect(m_viewport, &ViewportWidget::commandPaletteShortcut, this, &MainWindow::onOpenCommandPalette);
    connect(m_viewport, &ViewportWidget::driveModeToggled, this, [this](bool on) {
        if (m_driveBtn) {
            const QSignalBlocker bd(m_driveBtn);
            m_driveBtn->setChecked(on);
            m_driveBtn->setText(on ? "Exit Car (Esc)" : "Drive Car");
        }
        statusBar()->showMessage(on
            ? "DRIVING CHAOS VEHICLE — WASD/Arrows Steer · Space Handbrake/Drift · Shift Nitro · Esc Exit"
            : "Edit Mode · Q/W/E/R · End Floor · Ctrl+Space Drawer");
    });
    connect(m_viewport, &ViewportWidget::shadingModeRequested, this, [this](ViewportWidget::ShadingMode sm) {
        if (!m_modeCombo) return;
        const QSignalBlocker b(m_modeCombo);
        if (sm == ViewportWidget::ShadingMode::Raytrace) m_modeCombo->setCurrentIndex(1);
        else if (sm == ViewportWidget::ShadingMode::PathTrace) m_modeCombo->setCurrentIndex(2);
        else if (sm == ViewportWidget::ShadingMode::Clay) m_modeCombo->setCurrentIndex(3);
        else if (sm == ViewportWidget::ShadingMode::Normals) m_modeCombo->setCurrentIndex(4);
        else if (sm == ViewportWidget::ShadingMode::Slope) m_modeCombo->setCurrentIndex(5);
        else if (sm == ViewportWidget::ShadingMode::Curvature) m_modeCombo->setCurrentIndex(6);
        else m_modeCombo->setCurrentIndex(0);
    });

    /* Global Delete shortcut that works from Outliner OR Viewport without stealing text widget typing */
    auto* delShortcut = new QShortcut(QKeySequence(Qt::Key_Delete), this);
    delShortcut->setContext(Qt::WindowShortcut);
    connect(delShortcut, &QShortcut::activated, this, [this]() {
        QWidget* fw = QApplication::focusWidget();
        if (qobject_cast<QLineEdit*>(fw) || qobject_cast<QAbstractSpinBox*>(fw) ||
            qobject_cast<QPlainTextEdit*>(fw) || qobject_cast<QTextEdit*>(fw) ||
            qobject_cast<QComboBox*>(fw)) {
            return;
        }
        onDeleteSelected();
    });

    auto* cdShortcut = new QShortcut(QKeySequence("Ctrl+Space"), this);
    cdShortcut->setContext(Qt::WindowShortcut);
    connect(cdShortcut, &QShortcut::activated, this, &MainWindow::onToggleContentDrawer);

    auto* impShortcut = new QShortcut(QKeySequence("Ctrl+I"), this);
    impShortcut->setContext(Qt::WindowShortcut);
    connect(impShortcut, &QShortcut::activated, this, &MainWindow::onImportCustomMesh);

    auto* cmdKShortcut = new QShortcut(QKeySequence("Ctrl+K"), this);
    cmdKShortcut->setContext(Qt::WindowShortcut);
    connect(cmdKShortcut, &QShortcut::activated, this, &MainWindow::onOpenCommandPalette);

    auto* cmdPShortcut = new QShortcut(QKeySequence("Ctrl+P"), this);
    cmdPShortcut->setContext(Qt::WindowShortcut);
    connect(cmdPShortcut, &QShortcut::activated, this, &MainWindow::onOpenCommandPalette);

    m_vfxManager = new rmj_ui::VfxSystemManager();
    m_vfxManager->setRhi(rmj_engine_get_rhi(m_engine));
    m_viewport->setVfxManager(m_vfxManager);

    setupMenusAndToolbar();
    setupPlaceActorsDock();
    setupOutlinerDock();
    setupDetailsAndSystemsDock();
    setupBottomDrawerDock();
    setupTourGuide();
    resetLayout();

    /* UE5 Bottom Status Bar Controls: Content Drawer | Output Log | Console Cmd | Status Pills */
    auto* sbDrawerBtn = new QPushButton("Content Drawer", this);
    sbDrawerBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Content, QColor(147, 197, 253)));
    sbDrawerBtn->setIconSize(QSize(12, 12));
    sbDrawerBtn->setStyleSheet("padding: 1px 8px; font-size: 10px; font-weight: 700;");
    sbDrawerBtn->setToolTip("Toggle Content Drawer (Ctrl+Space)");
    connect(sbDrawerBtn, &QPushButton::clicked, this, &MainWindow::onToggleContentDrawer);
    statusBar()->addPermanentWidget(sbDrawerBtn);

    auto* sbLogBtn = new QPushButton("Output Log", this);
    sbLogBtn->setStyleSheet("padding: 1px 8px; font-size: 10px;");
    sbLogBtn->setToolTip("Show Output Log in bottom shelf");
    connect(sbLogBtn, &QPushButton::clicked, this, [this]() {
        if (m_workspaceTabs) m_workspaceTabs->setCurrentIndex(0);
        if (m_bottomDock && m_bottomTabs) {
            m_bottomDock->show();
            m_bottomTabs->setCurrentIndex(1);
        }
    });
    statusBar()->addPermanentWidget(sbLogBtn);

    m_consoleCmdEdit = new QLineEdit(this);
    m_consoleCmdEdit->setPlaceholderText("> Enter Console Cmd (help, stat unit, r.PathTracing, show collision)...");
    m_consoleCmdEdit->setMinimumWidth(260);
    m_consoleCmdEdit->setMaximumHeight(22);
    m_consoleCmdEdit->setStyleSheet("font-family: monospace; font-size: 10px; padding: 1px 6px;");
    connect(m_consoleCmdEdit, &QLineEdit::returnPressed, this, &MainWindow::onExecuteConsoleCommand);
    statusBar()->addPermanentWidget(m_consoleCmdEdit);

    auto makeSbPill = [this](const QString& init, const QString& colorHex) {
        auto* l = new QLabel(init, this);
        l->setStyleSheet(
            QString("background-color: #181c24; color: %1; border: 1px solid #282e3b; "
                    "border-radius: 3px; padding: 1px 8px; font-size: 10px; font-weight: 600;")
                .arg(colorHex));
        statusBar()->addPermanentWidget(l);
        return l;
    };
    m_sbSelLbl = makeSbPill("Selection: None", "#cbd5e1");
    m_sbSceneLbl = makeSbPill("Actors: 0", "#93c5fd");
    m_sbBackendLbl = makeSbPill("RHI: Active", "#6ee7b7");

    /* Default to Edit-Paused so objects stay under editor control until Play (PIE) */
    rmj_engine_set_paused(m_engine, true);
    onTimeOfDayChanged(140);
    refreshAllPanels();

    rmj_map* map = rmj_engine_get_map(m_engine);
    if (map && map->entity_count > 1) {
        selectActor({EditorSelType::Entity, map->entities[1].id});
    } else if (map && map->entity_count == 1) {
        selectActor({EditorSelType::Entity, map->entities[0].id});
    }

    logMessage("Ramanuj Studio ready — Material Editor, Landscape Sculpt, Character Rig, Particle FX, Code & Shaders, and Physics & AI active.");
    statusBar()->showMessage("Edit Mode · Q/W/E/R · End Floor · Ctrl+Space Drawer");
}

MainWindow::~MainWindow() {
    if (m_viewport) m_viewport->setVfxManager(nullptr);
    delete m_vfxManager;
    m_vfxManager = nullptr;
    if (m_pieSnapshot) {
        rmj_map_destroy(m_pieSnapshot);
        m_pieSnapshot = nullptr;
    }
}

void MainWindow::resizeEvent(QResizeEvent* event) {
    QMainWindow::resizeEvent(event);
    if (m_tourOverlay) m_tourOverlay->syncLayout();
}

void MainWindow::setupTourGuide() {
    m_tourOverlay = new rmj_ui::TourOverlayWidget(this);
    m_tourOverlay->setSteps({
        {
            "1. Zero-Project & Template Hub",
            "Start with a pure 0-object Blank Zero Project, a calibrated Studio Look-Dev stage, or the full PBR Showcase.",
            "Shortcut: Ctrl+N  |  Toolbar: Projects",
            [this]() -> QWidget* { return m_levelBtn; },
            nullptr
        },
        {
            "2. 3D Mesh Importer",
            "Import .obj, .glb, or .gltf models with live interactive 3D turntable preview, Z-Up -> Y-Up conversion, unit scaling, ground pivot alignment, cache optimization & 50% auto-LOD.",
            "Shortcut: Ctrl+I  |  Toolbar: Import Mesh",
            [this]() -> QWidget* { return m_importBtn; },
            nullptr
        },
        {
            "3. Interactive 3D Viewport, Raytracing & Landscape Sculpt",
            "Switch seamlessly between Lit PBR, Raytrace BVH, and Path Trace GI. Switch Editor Mode to Landscape Sculpt to raise/lower/smooth terrain directly.",
            "RMB Look | WASD+QE Fly | Q/W/E/R Tools | End Snap-to-Floor",
            [this]() -> QWidget* { return m_viewport; },
            [this]() { if (m_workspaceTabs) m_workspaceTabs->setCurrentIndex(0); }
        },
        {
            "4. Place Actors & Landscape Brushes",
            "Search and spawn architectural primitives, lights, physics props, terrain, skinned bipeds, or switch into Landscape Sculpt brush mode.",
            "Double-click class item or switch Modes dropdown -> Landscape Sculpt",
            [this]() -> QWidget* { return m_placeDock; },
            [this]() {
                if (m_workspaceTabs) m_workspaceTabs->setCurrentIndex(0);
                if (m_placeDock) m_placeDock->show();
            }
        },
        {
            "5. Hierarchical World Outliner",
            "Inspect, search, toggle eye visibility, duplicate, or delete every Entity, Light, AI Agent, and Terrain heightfield in the active world.",
            "Duplicate: Ctrl+D  |  Delete: Del  |  Focus: F",
            [this]() -> QWidget* { return m_outlinerDock; },
            [this]() {
                if (m_workspaceTabs) m_workspaceTabs->setCurrentIndex(0);
                if (m_outlinerDock) m_outlinerDock->show();
            }
        },
        {
            "6. Component Tree, Details + World Settings",
            "Scope properties via the Component Hierarchy, edit X/Y/Z transforms, physics restitution/friction, GGX PBR materials, CSM Split Lambda & PT GI Bounces.",
            "Tab Switch: Details | World Settings",
            [this]() -> QWidget* { return m_detailsDock; },
            [this]() {
                if (m_workspaceTabs) m_workspaceTabs->setCurrentIndex(0);
                if (m_detailsDock) m_detailsDock->show();
            }
        },
        {
            "7. Ramanuj Studio Tool Tabs & Play-In-Editor",
            "Switch top tabs for Mesh Modeling, Material Editor, Character Rig, Particle FX (CPU overlay), Code & Shaders IDE, and Physics & AI Simulation.",
            "Top Tabs | Status Bar: Content Drawer & > Console Cmd",
            [this]() -> QWidget* { return m_pieBtn; },
            [this]() { if (m_bottomDock) m_bottomDock->show(); }
        }
    });
}

void MainWindow::onStartTour() {
    if (m_tourOverlay) m_tourOverlay->startTour();
}

void MainWindow::onOpenProjectHub() {
    rmj_engine_stats st = rmj_engine_get_stats(m_engine);
    QString gpuBadge = QString("%1\n%2")
        .arg(st.active_backend == RMJ_BACKEND_VULKAN ? "Vulkan 1.4 RHI" : "OpenGL RHI")
        .arg(st.gpu.device_name[0] ? QString::fromUtf8(st.gpu.device_name) : QStringLiteral("GPU Accelerated"));
    rmj_ui::ZeroProjectDialog dlg(gpuBadge, this);
    if (dlg.exec() == QDialog::Accepted) {
        switch (dlg.choice()) {
            case rmj_ui::ProjectTemplateChoice::BlankZero:
                onNewEmptyVoidMap();
                break;
            case rmj_ui::ProjectTemplateChoice::ZeroAndImport:
                onNewEmptyVoidMap();
                onImportCustomMesh();
                break;
            case rmj_ui::ProjectTemplateChoice::StudioLookDev:
                onNewStudioFloorMap();
                break;
            case rmj_ui::ProjectTemplateChoice::DemoShowcase:
                onResetDemo();
                break;
            case rmj_ui::ProjectTemplateChoice::OpenWorld: {
                static const char* kBiomeNames[4] = {"alpine_valley", "desert_dunes", "cyber_city", "proving_grounds"};
                uint32_t biome = dlg.selectedBiome();
                QString wName = QString::fromUtf8(kBiomeNames[biome < 4u ? biome : 0u]);
                onBuildOpenWorld(wName, dlg.selectedWorldGrid(), dlg.selectedCellSize(), biome);
                break;
            }
            case rmj_ui::ProjectTemplateChoice::OpenMapFile: {
                QString mp = dlg.selectedFilePath();
                if (!mp.isEmpty()) {
                    if (isPieActive()) togglePiePlay(false);
                    rmj_map* m = rmj_map_load(mp.toUtf8().constData());
                    if (m) {
                        resetTransientWorldState();
                        rmj_engine_reload_world(m_engine, m);
                        rmj_map* cur = rmj_engine_get_map(m_engine);
                        selectActor(cur && cur->entity_count > 0 ? EditorSelection{EditorSelType::Entity, cur->entities[0].id} : EditorSelection{});
                        refreshAllPanels();
                        logMessage(QString("Loaded workspace map: %1").arg(mp));
                    }
                }
                break;
            }
            case rmj_ui::ProjectTemplateChoice::DropImportFile: {
                QString fp = dlg.selectedFilePath();
                if (!fp.isEmpty()) {
                    openImportDialog(fp);
                }
                break;
            }
            case rmj_ui::ProjectTemplateChoice::None:
            default:
                break;
        }
    } else if (dlg.tourRequested()) {
        onStartTour();
    }
}

void MainWindow::resetLayout() {
    m_levelWindow->addDockWidget(Qt::LeftDockWidgetArea, m_placeDock);
    m_levelWindow->addDockWidget(Qt::RightDockWidgetArea, m_outlinerDock);
    m_levelWindow->addDockWidget(Qt::RightDockWidgetArea, m_detailsDock);
    m_levelWindow->splitDockWidget(m_outlinerDock, m_detailsDock, Qt::Vertical);
    m_levelWindow->addDockWidget(Qt::BottomDockWidgetArea, m_bottomDock);

    m_placeDock->show();
    m_outlinerDock->show();
    m_detailsDock->show();
    m_bottomDock->show();

    m_levelWindow->resizeDocks({m_placeDock}, {225}, Qt::Horizontal);
    m_levelWindow->resizeDocks({m_outlinerDock, m_detailsDock}, {230, 530}, Qt::Vertical);
    m_levelWindow->resizeDocks({m_outlinerDock, m_detailsDock}, {415, 415}, Qt::Horizontal);
    m_levelWindow->resizeDocks({m_bottomDock}, {205}, Qt::Vertical);
    if (m_workspaceTabs) m_workspaceTabs->setCurrentIndex(0);
}

void MainWindow::setupMenusAndToolbar() {
    QMenu* fileMenu = menuBar()->addMenu("&File");
    fileMenu->addAction("Project Hub (Zero Project / Templates)...", QKeySequence::New, this, &MainWindow::onOpenProjectHub);
    fileMenu->addAction("New Empty Level (Clean Canvas)", this, &MainWindow::onNewEmptyVoidMap);
    fileMenu->addAction("New Studio Floor Stage", this, &MainWindow::onNewStudioFloorMap);
    fileMenu->addAction("Generate Vast Open World (Alpine 80x80)", this, [this]() {
        onBuildOpenWorld("alpine_valley", 80u, 3.2f, 0u);
    });
    fileMenu->addAction("Reset Demo Showcase", this, &MainWindow::onResetDemo);
    fileMenu->addSeparator();
    fileMenu->addAction("Open .rmjmap...", QKeySequence::Open, this, &MainWindow::onOpenMap);
    fileMenu->addAction("Stream Sub-Level (.rmjmap additive)...", this, &MainWindow::onStreamSubLevel);
    fileMenu->addAction("Save .rmjmap...", QKeySequence::Save, this, &MainWindow::onSaveMap);
    fileMenu->addAction("Import 3D Mesh (.obj / .glb / .gltf)...", QKeySequence("Ctrl+I"), this, &MainWindow::onImportCustomMesh);
    fileMenu->addAction("Export Render (PPM)...", this, &MainWindow::onExportPpm);
    fileMenu->addSeparator();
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
    editMenu->addAction("Delete Selected (Del)", this, &MainWindow::onDeleteSelected);
    editMenu->addAction("Clear All Level Actors", this, &MainWindow::onClearScene);
    editMenu->addSeparator();
    editMenu->addAction("Focus Selected (F in Viewport)", this, &MainWindow::onFocusSelected);
    editMenu->addAction("Snap Selected to Floor (End)", this, &MainWindow::onSnapSelectedToFloor);
    editMenu->addAction("Reset Camera", this, [this]() { m_viewport->resetCamera(); });

    QMenu* windowMenu = menuBar()->addMenu("&Window");
    windowMenu->addAction("Toggle Content Drawer (Ctrl+Space)", this, &MainWindow::onToggleContentDrawer);
    windowMenu->addSeparator();
    windowMenu->addAction("Level Editor Viewport", this, [this]() { if (m_workspaceTabs) m_workspaceTabs->setCurrentIndex(0); });
    windowMenu->addAction("Static Mesh Editor (Modeling)", this, [this]() { focusWorkspaceTab(1); });
    windowMenu->addAction("Material Graph Editor", this, [this]() { focusWorkspaceTab(2); });
    windowMenu->addAction("Character Rig Creator", this, [this]() { focusWorkspaceTab(3); });
    windowMenu->addAction("Particle FX Studio (CPU)", this, [this]() { focusWorkspaceTab(4); });
    windowMenu->addAction("Code && Shaders IDE", this, [this]() { focusWorkspaceTab(5); });
    windowMenu->addAction("Physics && AI Studio", this, [this]() { focusWorkspaceTab(6); });
    windowMenu->addSeparator();
    windowMenu->addAction("Reset Studio Dock Layout", this, &MainWindow::resetLayout);

    QMenu* toolsMenu = menuBar()->addMenu("&Tools");
    toolsMenu->addAction("Hot-Reload Shaders (Ctrl+R)", QKeySequence("Ctrl+R"), this, &MainWindow::onReloadShaders);
    toolsMenu->addSeparator();
    toolsMenu->addAction("Drop Dynamic Crate", this, &MainWindow::onDropCrate);
    toolsMenu->addAction("Launch Impulse Sphere", this, &MainWindow::onLaunchSphere);
    toolsMenu->addAction("Emit NPC Sound Stimulus", this, &MainWindow::onBroadcastSound);

    QMenu* helpMenu = menuBar()->addMenu("&Help");
    helpMenu->addAction("Interactive Studio Tour Guide...", this, &MainWindow::onStartTour);
    helpMenu->addAction("About Ramanuj Engine...", this, &MainWindow::onShowAbout);

    QToolBar* tb = addToolBar("Studio Toolbar");
    tb->setMovable(false);

    auto* brandBtn = new QPushButton(" RAMANUJ", tb);
    QIcon tbLogo = rmj_ui::buildMonogramIcon();
    if (!tbLogo.isNull()) {
        brandBtn->setIcon(tbLogo);
        brandBtn->setIconSize(QSize(18, 18));
    }
    brandBtn->setToolTip("About Ramanuj Engine");
    brandBtn->setStyleSheet(
        "QPushButton { background-color: #13161c; color: #f4f4f5; border: 1px solid #303642; "
        "border-radius: 4px; padding: 3px 9px; font-weight: 800; letter-spacing: 0.8px; }"
        "QPushButton:hover { border-color: #0070e0; background-color: #1c2430; }"
    );
    connect(brandBtn, &QPushButton::clicked, this, &MainWindow::onShowAbout);
    tb->addWidget(brandBtn);
    tb->addSeparator();

    auto* saveBtn = new QPushButton("Save", tb);
    saveBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Save));
    saveBtn->setIconSize(QSize(14, 14));
    saveBtn->setToolTip("Save current level (.rmjmap)");

    m_importBtn = new QPushButton("Import Mesh", tb);
    m_importBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Import, QColor(147, 197, 253)));
    m_importBtn->setIconSize(QSize(14, 14));
    m_importBtn->setToolTip("Open Blender-Grade 3D Mesh Importer (.obj / .glb / .gltf) (Ctrl+I)");

    m_levelBtn = new QToolButton(tb);
    m_levelBtn->setText("Projects");
    m_levelBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Level));
    m_levelBtn->setIconSize(QSize(14, 14));
    m_levelBtn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    m_levelBtn->setPopupMode(QToolButton::MenuButtonPopup);
    m_levelBtn->setToolTip("Zero-Project Hub & Level Templates (Ctrl+N)");
    connect(m_levelBtn, &QToolButton::clicked, this, &MainWindow::onOpenProjectHub);
    auto* levelMenu = new QMenu(m_levelBtn);
    levelMenu->addAction("Open Project Hub (Ctrl+N)...", this, &MainWindow::onOpenProjectHub);
    levelMenu->addSeparator();
    levelMenu->addAction("New Blank Zero Project", this, &MainWindow::onNewEmptyVoidMap);
    levelMenu->addAction("New Studio Look-Dev Stage", this, &MainWindow::onNewStudioFloorMap);
    levelMenu->addAction("Generate Open World: Alpine Valley (80x80)", this, [this]() { onBuildOpenWorld("alpine_valley", 80u, 3.2f, 0u); });
    levelMenu->addAction("Generate Open World: Desert Dunes (80x80)", this, [this]() { onBuildOpenWorld("desert_dunes", 80u, 3.2f, 1u); });
    levelMenu->addAction("Generate Open World: Cyber City (80x80)", this, [this]() { onBuildOpenWorld("cyber_city", 80u, 3.2f, 2u); });
    levelMenu->addAction("Generate Open World: Stunt Proving Grounds (Huge 128x128)", this, [this]() { onBuildOpenWorld("proving_grounds", 128u, 4.0f, 3u); });
    levelMenu->addAction("Reset Demo Showcase", this, &MainWindow::onResetDemo);
    levelMenu->addSeparator();
    levelMenu->addAction("Stream Sub-Level (.rmjmap additive)...", this, &MainWindow::onStreamSubLevel);
    levelMenu->addAction("Clear All Actors", this, &MainWindow::onClearScene);
    m_levelBtn->setMenu(levelMenu);

    connect(saveBtn,     &QPushButton::clicked, this, &MainWindow::onSaveMap);
    connect(m_importBtn, &QPushButton::clicked, this, &MainWindow::onImportCustomMesh);
    tb->addWidget(saveBtn);
    tb->addWidget(m_importBtn);
    tb->addWidget(m_levelBtn);
    tb->addSeparator();

    /* Editor Modes Switcher */
    m_editorModeCombo = new QComboBox(tb);
    m_editorModeCombo->addItem("Selection Mode");
    m_editorModeCombo->addItem("Landscape Sculpt");
    m_editorModeCombo->addItem("Modeling Mode");
    m_editorModeCombo->addItem("Physics & AI");
    m_editorModeCombo->setToolTip("Editor Modes Toolbar (Selection, Landscape Sculpting, Static Mesh Modeling, Physics & AI)");
    connect(m_editorModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int modeIdx) {
        if (modeIdx == 0) {
            if (m_workspaceTabs) m_workspaceTabs->setCurrentIndex(0);
            if (m_leftModeStack) m_leftModeStack->setCurrentIndex(0);
            if (m_placeDock) m_placeDock->setWindowTitle("PLACE ACTORS");
            if (m_viewport) m_viewport->setEditorMode(ViewportWidget::EditorMode::Selection);
        } else if (modeIdx == 1) {
            if (m_workspaceTabs) m_workspaceTabs->setCurrentIndex(0);
            if (m_placeDock) {
                m_placeDock->show();
                m_placeDock->setWindowTitle("LANDSCAPE SCULPT");
            }
            if (m_leftModeStack) m_leftModeStack->setCurrentIndex(1);
            if (m_viewport) m_viewport->setEditorMode(ViewportWidget::EditorMode::Landscape);
        } else if (modeIdx == 2) {
            focusWorkspaceTab(1);
        } else if (modeIdx == 3) {
            focusWorkspaceTab(6);
        }
    });
    tb->addWidget(m_editorModeCombo);
    tb->addSeparator();

    /* Transport Bar (Play / Drive Car / Pause / Step) */
    m_pieBtn = new QPushButton("Play PIE", tb);
    m_pieBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Play, Qt::white));
    m_pieBtn->setIconSize(QSize(13, 13));
    m_pieBtn->setObjectName("piePlayBtn");
    m_pieBtn->setCheckable(true);
    m_pieBtn->setToolTip("Play In Editor: snapshots entire level and rolls back cleanly on Stop");
    connect(m_pieBtn, &QPushButton::toggled, this, &MainWindow::onPieToggled);
    tb->addWidget(m_pieBtn);

    m_driveBtn = new QPushButton("Drive Car", tb);
    m_driveBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Move, Qt::white));
    m_driveBtn->setIconSize(QSize(13, 13));
    m_driveBtn->setCheckable(true);
    m_driveBtn->setStyleSheet(
        "QPushButton { background-color: #1e3a5f; color: #e0f2fe; border: 1px solid #38bdf8; border-radius: 4px; padding: 3px 9px; font-weight: 600; }"
        "QPushButton:checked { background-color: #0284c7; color: #ffffff; border: 1px solid #7dd3fc; }"
    );
    m_driveBtn->setToolTip("Possess selected or nearest 4-wheel Vehicle (WASD/Arrows Steer · Space Drift · Shift Nitro · Esc Exit)");
    connect(m_driveBtn, &QPushButton::toggled, this, &MainWindow::onToggleDriveMode);
    tb->addWidget(m_driveBtn);

    m_playPauseBtn = new QPushButton("Sim Paused", tb);
    m_playPauseBtn->setObjectName("canvasActionBtn");
    m_playPauseBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Pause));
    m_playPauseBtn->setIconSize(QSize(13, 13));
    m_playPauseBtn->setCheckable(true);
    m_playPauseBtn->setChecked(true);
    m_playPauseBtn->setToolTip("Pause / Resume physics & AI simulation in viewport");
    connect(m_playPauseBtn, &QPushButton::toggled, this, &MainWindow::onPlayPauseToggled);
    tb->addWidget(m_playPauseBtn);

    auto* stepBtn = new QPushButton("Step", tb);
    stepBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Step));
    stepBtn->setIconSize(QSize(13, 13));
    stepBtn->setToolTip("Advance simulation by one 16ms frame");
    connect(stepBtn, &QPushButton::clicked, this, &MainWindow::onStepFrame);
    tb->addWidget(stepBtn);
    tb->addSeparator();

    m_modeCombo = new QComboBox(tb);
    m_modeCombo->addItem("Lit PBR");
    m_modeCombo->addItem("Raytrace BVH");
    m_modeCombo->addItem("Path Trace GI");
    m_modeCombo->addItem("Geo: Clay");
    m_modeCombo->addItem("Geo: Normals");
    m_modeCombo->addItem("Geo: Slope");
    m_modeCombo->addItem("Geo: Curvature");
    m_modeCombo->setToolTip("Active Renderer Pipeline & Geometry Buffer View");
    connect(m_modeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onRenderModeChanged);
    tb->addWidget(m_modeCombo);

    m_scaleCombo = new QComboBox(tb);
    m_scaleCombo->addItem("100%", 1.0f);
    m_scaleCombo->addItem("75%",  0.75f);
    m_scaleCombo->addItem("50%",  0.50f);
    m_scaleCombo->addItem("35%",  0.35f);
    m_scaleCombo->setCurrentIndex(1);
    m_scaleCombo->setToolTip("Viewport Render Resolution Scale");
    connect(m_scaleCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onResScaleChanged);
    tb->addWidget(m_scaleCombo);

    tb->addSeparator();
    m_cmdPaletteBtn = new QPushButton(" Search...  Ctrl+K", tb);
    m_cmdPaletteBtn->setObjectName("cmdTriggerBtn");
    m_cmdPaletteBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Search, QColor(148, 163, 184)));
    m_cmdPaletteBtn->setIconSize(QSize(13, 13));
    m_cmdPaletteBtn->setMinimumWidth(122);
    m_cmdPaletteBtn->setToolTip("Fuzzy Studio Command & Actor Palette (Ctrl+K or Ctrl+P)");
    connect(m_cmdPaletteBtn, &QPushButton::clicked, this, &MainWindow::onOpenCommandPalette);
    tb->addWidget(m_cmdPaletteBtn);

    auto* spacer = new QWidget(tb);
    spacer->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    tb->addWidget(spacer);

    auto* undoBtn = new QPushButton("Undo", tb);
    undoBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Undo));
    undoBtn->setIconSize(QSize(13, 13));
    undoBtn->setToolTip("Undo (Ctrl+Z)");
    auto* redoBtn = new QPushButton("Redo", tb);
    redoBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Redo));
    redoBtn->setIconSize(QSize(13, 13));
    redoBtn->setToolTip("Redo (Ctrl+Y)");
    connect(undoBtn, &QPushButton::clicked, m_undoStack, &QUndoStack::undo);
    connect(redoBtn, &QPushButton::clicked, m_undoStack, &QUndoStack::redo);
    tb->addWidget(undoBtn);
    tb->addWidget(redoBtn);
    tb->addSeparator();

    m_tourBtn = new QPushButton("Tour", tb);
    m_tourBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Tour, QColor(147, 197, 253)));
    m_tourBtn->setIconSize(QSize(13, 13));
    m_tourBtn->setToolTip("Start Interactive Studio Guided Tour");
    connect(m_tourBtn, &QPushButton::clicked, this, &MainWindow::onStartTour);
    tb->addWidget(m_tourBtn);
    tb->setStyleSheet("QToolBar { spacing: 3px; } QToolBar QPushButton { padding: 3px 6px; }");
}

void MainWindow::setupPlaceActorsDock() {
    m_placeDock = new QDockWidget("PLACE ACTORS", m_levelWindow);
    m_placeDock->setMinimumWidth(215);
    m_leftModeStack = new QStackedWidget(m_placeDock);

    /* Page 0: Place Actors Library */
    auto* root = new QWidget(m_leftModeStack);
    root->setObjectName("dockBody");
    auto* vbox = new QVBoxLayout(root);
    vbox->setContentsMargins(6, 6, 6, 6);
    vbox->setSpacing(6);

    m_placeFilter = new QLineEdit(root);
    m_placeFilter->setPlaceholderText("Search Classes...");
    m_placeFilter->setClearButtonEnabled(true);
    vbox->addWidget(m_placeFilter);

    m_placeCategoryCombo = new QComboBox(root);
    m_placeCategoryCombo->addItem("All Classes");
    m_placeCategoryCombo->addItem("Basic Shapes");
    m_placeCategoryCombo->addItem("Lights");
    m_placeCategoryCombo->addItem("Physics Props");
    m_placeCategoryCombo->addItem("Vehicles & Stunts");
    m_placeCategoryCombo->addItem("Nature & Props");
    m_placeCategoryCombo->addItem("AI & Pawns");
    vbox->addWidget(m_placeCategoryCombo);

    m_placeList = new QListWidget(root);
    m_placeList->setAlternatingRowColors(true);
    m_placeList->setIconSize(QSize(26, 26));
    m_placeList->setSpacing(2);
    vbox->addWidget(m_placeList, 1);

    auto populatePlaceList = [this]() {
        QString cat = m_placeCategoryCombo->currentText();
        QString f = m_placeFilter->text().trimmed().toLower();
        m_placeList->clear();
        for (const auto& p : kPlacePresets) {
            if (cat != "All Classes" && QString::fromUtf8(p.category) != cat) continue;
            QString lbl = QString::fromUtf8(p.label);
            if (!f.isEmpty() && !lbl.toLower().contains(f) && !QString::fromUtf8(p.desc).toLower().contains(f)) continue;
            auto* it = new QListWidgetItem(makePlaceCategoryIcon(p.category, p.id), lbl);
            it->setToolTip(QString("%1 — %2").arg(p.label).arg(p.desc));
            it->setSizeHint(QSize(0, 34));
            it->setData(Qt::UserRole, QString::fromUtf8(p.id));
            m_placeList->addItem(it);
        }
        if (m_placeList->count() > 0) m_placeList->setCurrentRow(0);
    };

    connect(m_placeFilter, &QLineEdit::textChanged, this, populatePlaceList);
    connect(m_placeCategoryCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, populatePlaceList);
    connect(m_placeList, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* item) {
        if (item) onPlacePresetActor(item->data(Qt::UserRole).toString());
    });

    auto* spawnBtn = new QPushButton("+ Place at Camera", root);
    spawnBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D, QColor(147, 197, 253)));
    spawnBtn->setToolTip("Spawn selected class in front of viewport camera");
    connect(spawnBtn, &QPushButton::clicked, this, [this]() {
        QListWidgetItem* cur = m_placeList->currentItem();
        if (cur) onPlacePresetActor(cur->data(Qt::UserRole).toString());
    });
    vbox->addWidget(spawnBtn);
    populatePlaceList();
    m_leftModeStack->addWidget(root);

    /* Page 1: UE5 Landscape Sculpt Brush Palette */
    auto* landPage = new QWidget(m_leftModeStack);
    landPage->setObjectName("dockBody");
    auto* lv = new QVBoxLayout(landPage);
    lv->setContentsMargins(8, 8, 8, 8);
    lv->setSpacing(8);

    auto* lh = new QLabel("LANDSCAPE SCULPT BRUSHES", landPage);
    lh->setStyleSheet("color: #6ee7b7; font-weight: 800; font-size: 11px;");
    lv->addWidget(lh);

    auto* lHint = new QLabel("Left-Click & Drag directly on the terrain in the 3D Viewport to sculpt heights in real time.", landPage);
    lHint->setWordWrap(true);
    lHint->setStyleSheet("color: #94a3b8; font-size: 11px;");
    lv->addWidget(lHint);

    QFormLayout* lf = new QFormLayout();
    lf->setSpacing(6);
    m_landscapeOpCombo = new QComboBox(landPage);
    m_landscapeOpCombo->addItem("Sculpt Raise (+Y)", 0);
    m_landscapeOpCombo->addItem("Sculpt Lower (-Y)", 1);
    m_landscapeOpCombo->addItem("Smooth Brush", 2);
    m_landscapeOpCombo->addItem("Flatten Brush", 3);
    m_landscapeOpCombo->addItem("Terrace Brush", 4);
    m_landscapeOpCombo->addItem("Local Erode Brush", 5);
    lf->addRow("Brush:", m_landscapeOpCombo);

    m_brushRadSlider = new QSlider(Qt::Horizontal, landPage);
    m_brushRadSlider->setRange(10, 150);
    m_brushRadSlider->setValue(40);
    auto* radLbl = new QLabel("4.0 m", landPage);
    auto* radRow = new QHBoxLayout();
    radRow->addWidget(m_brushRadSlider, 1);
    radRow->addWidget(radLbl);
    lf->addRow("Radius:", radRow);

    m_brushStrSlider = new QSlider(Qt::Horizontal, landPage);
    m_brushStrSlider->setRange(5, 150);
    m_brushStrSlider->setValue(40);
    auto* strLbl = new QLabel("0.40", landPage);
    auto* strRow = new QHBoxLayout();
    strRow->addWidget(m_brushStrSlider, 1);
    strRow->addWidget(strLbl);
    lf->addRow("Strength:", strRow);
    lv->addLayout(lf);

    auto pushBrush = [this, radLbl, strLbl]() {
        float r = (float)m_brushRadSlider->value() * 0.1f;
        float s = (float)m_brushStrSlider->value() * 0.01f;
        radLbl->setText(QString("%1 m").arg(r, 0, 'f', 1));
        strLbl->setText(QString("%1").arg(s, 0, 'f', 2));
        if (m_viewport) {
            m_viewport->setLandscapeBrush(m_landscapeOpCombo->currentData().toInt(), r, s);
        }
    };
    connect(m_landscapeOpCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, pushBrush);
    connect(m_brushRadSlider, &QSlider::valueChanged, this, pushBrush);
    connect(m_brushStrSlider, &QSlider::valueChanged, this, pushBrush);

    auto* mkTerrBtn = new QPushButton("Build / Reset Hills Terrain", landPage);
    mkTerrBtn->setObjectName("accentBtn");
    connect(mkTerrBtn, &QPushButton::clicked, this, &MainWindow::onRebuildTerrain);
    lv->addWidget(mkTerrBtn);

    auto* hydroBtn = new QPushButton("Hydraulic Erode (GPU Compute)", landPage);
    hydroBtn->setToolTip("Dispatch ping-pong hydraulic rain/gully erosion compute passes across the heightfield");
    connect(hydroBtn, &QPushButton::clicked, this, [this]() {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_terrain_erode_params ep = {RMJ_TERRAIN_ERODE_HYDRAULIC, 32U, 0.35f, 0.65f, 0.45f, 0.85f, false};
        if (rmj_terrain_erode(map, rmj_engine_get_rhi(m_engine), &ep)) {
            rmj_engine_mark_scene_dirty(m_engine);
            if (m_viewport) m_viewport->requestRedraw(2);
            refreshAllPanels();
            logMessage("Ran 32-step GPU Compute Hydraulic Erosion pass.");
        }
    });
    lv->addWidget(hydroBtn);

    auto* thermBtn = new QPushButton("Thermal Talus Erode (GPU)", landPage);
    thermBtn->setToolTip("Relax steep cliffs above angle of repose with mass-conserving GPU talus compute");
    connect(thermBtn, &QPushButton::clicked, this, [this]() {
        rmj_map* map = rmj_engine_get_map(m_engine);
        rmj_terrain_erode_params ep = {RMJ_TERRAIN_ERODE_THERMAL, 24U, 0.30f, 0.55f, 0.45f, 0.80f, false};
        if (rmj_terrain_erode(map, rmj_engine_get_rhi(m_engine), &ep)) {
            rmj_engine_mark_scene_dirty(m_engine);
            if (m_viewport) m_viewport->requestRedraw(2);
            refreshAllPanels();
            logMessage("Ran 24-step GPU Compute Thermal Talus Erosion pass.");
        }
    });
    lv->addWidget(thermBtn);

    auto* splineBtn = new QPushButton("Carve Road Spline (Catmull-Rom)", landPage);
    splineBtn->setToolTip("Grade a smooth winding mountain highway across the terrain using Catmull-Rom splines");
    connect(splineBtn, &QPushButton::clicked, this, [this]() {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map || !map->terrain.heights) return;
        f32 span = (f32)(map->terrain.grid_x - 1U) * map->terrain.cell_size * 0.42f;
        rmj_vec3 pts[4] = {
            rmj_v3(-span, map->terrain.origin.y + 1.5f, -span * 0.5f),
            rmj_v3(-span * 0.3f, map->terrain.origin.y + 2.2f, span * 0.35f),
            rmj_v3(span * 0.35f, map->terrain.origin.y + 1.8f, -span * 0.35f),
            rmj_v3(span, map->terrain.origin.y + 1.2f, span * 0.45f)
        };
        if (rmj_terrain_carve_spline(map, pts, 4U, 6.0f, 8.0f, 0.0f)) {
            rmj_engine_mark_scene_dirty(m_engine);
            if (m_viewport) m_viewport->requestRedraw(2);
            refreshAllPanels();
            logMessage("Carved Catmull-Rom spline road across terrain.");
        }
    });
    lv->addWidget(splineBtn);

    auto* dslTerrBtn = new QPushButton("Eval scripts/world_terrain.rmjlang", landPage);
    dslTerrBtn->setToolTip("Compile RamanujDSL kernel and synthesize procedural terrain heights via autodiff VM");
    connect(dslTerrBtn, &QPushButton::clicked, this, [this]() {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map || !map->terrain.heights) return;
        QFile f("scripts/world_terrain.rmjlang");
        if (!f.open(QIODevice::ReadOnly)) return;
        QByteArray src = f.readAll();
        rmj_lang_diag diags[8];
        u32 dcnt = 0;
        rmj_lang_program* prog = rmj_lang_compile(src.constData(), "world_terrain.rmjlang", diags, 8, &dcnt);
        if (prog) {
            if (rmj_terrain_eval_lang(map, prog, "terrain_height", nullptr)) {
                rmj_engine_mark_scene_dirty(m_engine);
                if (m_viewport) m_viewport->requestRedraw(2);
                refreshAllPanels();
                logMessage("Evaluated RamanujDSL kernel 'terrain_height' onto terrain.");
            }
            rmj_lang_program_destroy(prog);
        }
    });
    lv->addWidget(dslTerrBtn);

    auto* exitSculptBtn = new QPushButton("Exit to Selection Mode", landPage);
    connect(exitSculptBtn, &QPushButton::clicked, this, [this]() {
        if (m_editorModeCombo) m_editorModeCombo->setCurrentIndex(0);
    });
    lv->addWidget(exitSculptBtn);
    lv->addStretch(1);
    m_leftModeStack->addWidget(landPage);

    m_placeDock->setWidget(m_leftModeStack);
}

void MainWindow::setupOutlinerDock() {
    m_outlinerDock = new QDockWidget("WORLD OUTLINER", m_levelWindow);
    m_outlinerDock->setMinimumWidth(375);
    auto* root = new QWidget(m_outlinerDock);
    root->setObjectName("dockBody");
    auto* vbox = new QVBoxLayout(root);
    vbox->setContentsMargins(6, 6, 6, 6);
    vbox->setSpacing(5);

    auto* topRow = new QHBoxLayout();
    topRow->setSpacing(4);
    m_outlinerFilter = new QLineEdit(root);
    m_outlinerFilter->setPlaceholderText("Search Outliner...");
    m_outlinerFilter->setClearButtonEnabled(true);
    connect(m_outlinerFilter, &QLineEdit::textChanged, this, &MainWindow::onOutlinerFilterChanged);
    topRow->addWidget(m_outlinerFilter, 1);

    auto* dupBtn = new QPushButton("Dup", root);
    dupBtn->setToolTip("Duplicate selected actor (Ctrl+D)");
    connect(dupBtn, &QPushButton::clicked, this, &MainWindow::onDuplicateSelected);
    topRow->addWidget(dupBtn);

    auto* delBtn = new QPushButton("Del", root);
    delBtn->setObjectName("dangerBtn");
    delBtn->setToolTip("Delete selected Entity, Light, NPC, or Terrain (Del)");
    connect(delBtn, &QPushButton::clicked, this, &MainWindow::onDeleteSelected);
    topRow->addWidget(delBtn);

    vbox->addLayout(topRow);

    /* Type Filter Pills (All | Meshes | Lights | NPCs) */
    auto* pillRow = new QHBoxLayout();
    pillRow->setSpacing(4);
    auto* pAll    = new QPushButton("All", root);
    auto* pMeshes = new QPushButton("Meshes", root);
    auto* pLights = new QPushButton("Lights", root);
    auto* pNpcs   = new QPushButton("NPCs", root);
    QList<QPushButton*> fpills = {pAll, pMeshes, pLights, pNpcs};
    for (int i = 0; i < fpills.size(); ++i) {
        fpills[i]->setObjectName("filterPill");
        fpills[i]->setCheckable(true);
        fpills[i]->setChecked(i == 0);
        connect(fpills[i], &QPushButton::clicked, this, [this, i, fpills]() {
            m_outlinerCategoryFilter = i;
            for (int j = 0; j < fpills.size(); ++j) {
                fpills[j]->setChecked(j == i);
            }
            refreshOutliner();
        });
        pillRow->addWidget(fpills[i], 1);
    }
    vbox->addLayout(pillRow);

    m_outlinerTree = new QTreeWidget(root);
    m_outlinerTree->setColumnCount(3);
    m_outlinerTree->setHeaderLabels({"Actor", "Type", "State"});
    m_outlinerTree->setAlternatingRowColors(true);
    m_outlinerTree->setRootIsDecorated(true);
    m_outlinerTree->setTextElideMode(Qt::ElideRight);
    m_outlinerTree->setContextMenuPolicy(Qt::CustomContextMenu);
    m_outlinerTree->header()->setStretchLastSection(false);
    m_outlinerTree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    m_outlinerTree->header()->setSectionResizeMode(1, QHeaderView::Fixed);
    m_outlinerTree->header()->setSectionResizeMode(2, QHeaderView::Fixed);
    m_outlinerTree->setColumnWidth(1, 92);
    m_outlinerTree->setColumnWidth(2, 64);

    connect(m_outlinerTree, &QTreeWidget::itemSelectionChanged, this, &MainWindow::onOutlinerItemSelected);
    connect(m_outlinerTree, &QTreeWidget::itemDoubleClicked, this, &MainWindow::onOutlinerDoubleClicked);
    connect(m_outlinerTree, &QTreeWidget::customContextMenuRequested, this, &MainWindow::onOutlinerContextMenu);
    connect(m_outlinerTree, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* item, int col) {
        if (m_uiUpdateDepth > 0 || col != 0 || !item) return;
        if (item->data(0, Qt::UserRole).toInt() != (int)EditorSelType::Entity) return;
        u32 eid = item->data(0, Qt::UserRole + 1).toUInt();
        rmj_map* map = rmj_engine_get_map(m_engine);
        int idx = findEntityIndexById(map, eid);
        if (idx < 0) return;
        bool hidden = (item->checkState(0) != Qt::Checked);
        if (map->entities[idx].editor_hidden == hidden) return;
        map->entities[idx].editor_hidden = hidden;
        item->setToolTip(0, hidden ? "Hidden in Editor Viewport (click eye box to show)" : "Visible in Editor Viewport");
        rmj_engine_mark_scene_dirty(m_engine);
        if (m_viewport) m_viewport->requestRedraw(2);
    });
    vbox->addWidget(m_outlinerTree, 1);

    m_outlinerDock->setWidget(root);
}

void MainWindow::setupDetailsAndSystemsDock() {
    m_detailsDock = new QDockWidget("DETAILS + WORLD SETTINGS", m_levelWindow);
    m_detailsDock->setMinimumWidth(395);

    m_rightTabs = new QTabWidget(m_detailsDock);

    /* TAB 1: Context-sensitive UE5 Details Panel */
    auto* detailsHost = new QWidget(m_rightTabs);
    auto* detV = new QVBoxLayout(detailsHost);
    detV->setContentsMargins(4, 5, 4, 4);
    detV->setSpacing(4);

    m_detailsFilter = new QLineEdit(detailsHost);
    m_detailsFilter->setPlaceholderText("Filter Details sections (Transform, Physics, Material, LOD)...");
    m_detailsFilter->setClearButtonEnabled(true);
    detV->addWidget(m_detailsFilter);

    auto* detScroll = new QScrollArea(detailsHost);
    detScroll->setWidgetResizable(true);
    detScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    detScroll->setFrameShape(QFrame::NoFrame);
    detV->addWidget(detScroll, 1);

    m_detailsStack = new QStackedWidget(detScroll);
    m_detailsStack->setMinimumWidth(0);

    connect(m_detailsFilter, &QLineEdit::textChanged, this, [this](const QString& txt) {
        QString q = txt.trimmed().toLower();
        for (int p = 1; p < m_detailsStack->count(); ++p) {
            QWidget* page = m_detailsStack->widget(p);
            if (!page) continue;
            for (QFrame* sec : page->findChildren<QFrame*>(QStringLiteral("ueSection"))) {
                if (q.isEmpty()) { sec->setVisible(true); continue; }
                bool hit = false;
                for (QWidget* w : sec->findChildren<QWidget*>()) {
                    if (auto* btn = qobject_cast<QAbstractButton*>(w)) {
                        if (btn->text().toLower().contains(q)) { hit = true; break; }
                    } else if (auto* lbl = qobject_cast<QLabel*>(w)) {
                        if (lbl->text().toLower().contains(q)) { hit = true; break; }
                    }
                }
                sec->setVisible(hit);
            }
        }
    });

    /* Page 0: Empty selection (Illustrated Quick-Start State) */
    auto* p0 = new QWidget(m_detailsStack);
    auto* p0Lay = new QVBoxLayout(p0);
    p0Lay->setContentsMargins(16, 26, 16, 16);
    p0Lay->setSpacing(10);

    auto* p0Ico = new QLabel(p0);
    p0Ico->setAlignment(Qt::AlignCenter);
    p0Ico->setPixmap(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D, QColor(96, 165, 250), 36).pixmap(36, 36));
    p0Lay->addWidget(p0Ico);

    auto* emptyTitle = new QLabel("No Actor Selected", p0);
    emptyTitle->setAlignment(Qt::AlignCenter);
    emptyTitle->setStyleSheet("color: #e4e6eb; font-size: 13px; font-weight: 800;");
    p0Lay->addWidget(emptyTitle);

    auto* emptyLbl = new QLabel("Click an Actor, Light, or NPC in the 3D Viewport or World Outliner, or spawn one below:", p0);
    emptyLbl->setWordWrap(true);
    emptyLbl->setAlignment(Qt::AlignCenter);
    emptyLbl->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    emptyLbl->setStyleSheet("color: #9ca3af; font-size: 11px;");
    p0Lay->addWidget(emptyLbl);

    auto* qRow = new QHBoxLayout();
    qRow->setSpacing(6);
    auto* qCube = new QPushButton("+ Cube", p0);
    auto* qLight = new QPushButton("+ Light", p0);
    auto* qImp = new QPushButton("Import 3D", p0);
    for (QPushButton* qb : {qCube, qLight, qImp}) {
        qb->setMinimumWidth(60);
        qb->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    }
    qImp->setObjectName("accentBtn");
    qImp->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Import, Qt::white));
    connect(qCube, &QPushButton::clicked, this, [this]() { onPlacePresetActor("cube"); });
    connect(qLight, &QPushButton::clicked, this, [this]() { onPlacePresetActor("light_warm"); });
    connect(qImp, &QPushButton::clicked, this, &MainWindow::onImportCustomMesh);
    qRow->addWidget(qCube);
    qRow->addWidget(qLight);
    qRow->addWidget(qImp);
    p0Lay->addLayout(qRow);
    p0Lay->addStretch(1);
    m_detailsStack->addWidget(p0);

    /* Page 1: Entity Details */
    auto* p1 = new QWidget(m_detailsStack);
    auto* p1v = new QVBoxLayout(p1);
    p1v->setContentsMargins(6, 6, 6, 6);
    p1v->setSpacing(8);

    QFormLayout* compForm = nullptr;
    p1v->addWidget(makeCollapsibleSection(p1, "Component Outliner Hierarchy", &compForm, true));
    m_compTree = new QTreeWidget(p1);
    m_compTree->setHeaderLabels({"Component", "Asset / Binding"});
    m_compTree->setMaximumHeight(92);
    m_compTree->setIndentation(14);
    m_compTree->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    connect(m_compTree, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* item, int) {
        if (!item) return;
        const QString lbl = item->text(0);
        const bool all = lbl.contains("(Self)");
        const bool isMesh = all || lbl.contains("Mesh");
        const bool isPhys = all || lbl.contains("Collision");
        const bool isMat = all || lbl.contains("Material");
        if (m_secMesh) m_secMesh->setVisible(isMesh);
        if (m_secTransform) m_secTransform->setVisible(all || isMesh);
        if (m_secPhysics) m_secPhysics->setVisible(isPhys);
        if (m_secMaterial) m_secMaterial->setVisible(isMat);
    });
    compForm->addRow(m_compTree);

    QFormLayout* idForm = nullptr;
    m_secMesh = makeCollapsibleSection(p1, "Actor Identification + Mesh", &idForm, true);
    p1v->addWidget(m_secMesh);
    m_entNameEdit = new QLineEdit(p1);
    m_entNameEdit->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    m_entNameEdit->setMinimumWidth(60);
    connect(m_entNameEdit, &QLineEdit::editingFinished, this, &MainWindow::onApplyEntityInspector);
    m_entMetaLabel = new QLabel("-", p1);
    m_entMetaLabel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    m_entMetaLabel->setMinimumWidth(60);
    m_entMetaLabel->setStyleSheet("color: #93c5fd; font-weight: 600;");
    m_entMeshAssetCombo = new QComboBox(p1);
    m_entMeshAssetCombo->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    m_entMeshAssetCombo->setMinimumWidth(60);
    m_entMeshAssetCombo->setToolTip("Swap this Actor's StaticMesh / ProceduralMesh / Character Rig asset live");
    connect(m_entMeshAssetCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
        if (m_uiUpdateDepth > 0) return;
        onApplyEntityInspector();
    });
    m_entMeshAssetLabel = new QLabel("-", p1);
    m_entMeshAssetLabel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    m_entMeshAssetLabel->setMinimumWidth(60);
    m_entMeshAssetLabel->setStyleSheet("color: #cbd5e1;");
    auto* meshBtnRow = new QHBoxLayout();
    meshBtnRow->setSpacing(4);
    auto* impMeshBtn = new QPushButton("Import Mesh", p1);
    impMeshBtn->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    impMeshBtn->setMinimumWidth(60);
    impMeshBtn->setToolTip("Import external .obj / .glb / .gltf 3D mesh");
    connect(impMeshBtn, &QPushButton::clicked, this, &MainWindow::onImportCustomMesh);
    m_entGenLodBtn = new QPushButton("50% LOD", p1);
    m_entGenLodBtn->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    m_entGenLodBtn->setMinimumWidth(60);
    m_entGenLodBtn->setToolTip("Generate spatially decimated 50% LOD for selected custom mesh");
    connect(m_entGenLodBtn, &QPushButton::clicked, this, &MainWindow::onGenerateSelectedLod);
    meshBtnRow->addWidget(impMeshBtn, 1);
    meshBtnRow->addWidget(m_entGenLodBtn, 1);
    idForm->addRow("Name:", m_entNameEdit);
    idForm->addRow("Class / ID:", m_entMetaLabel);
    idForm->addRow("Active Mesh:", m_entMeshAssetCombo);
    idForm->addRow("Geometry Info:", m_entMeshAssetLabel);
    idForm->addRow("Mesh Tools:", meshBtnRow);

    QFormLayout* trForm = nullptr;
    m_secTransform = makeCollapsibleSection(p1, "Transform", &trForm, true);
    p1v->addWidget(m_secTransform);

    auto makeXyzRow = [this](QWidget* parent, QDoubleSpinBox*& sx, QDoubleSpinBox*& sy, QDoubleSpinBox*& sz,
                             double lo, double hi, double step, double resetVal) {
        auto* row = new QHBoxLayout();
        row->setSpacing(2);
        sx = makeAxisSpin(parent, "axisX", lo, hi, step);
        sy = makeAxisSpin(parent, "axisY", lo, hi, step);
        sz = makeAxisSpin(parent, "axisZ", lo, hi, step);
        auto* rst = new QToolButton(parent);
        rst->setObjectName("tinyIconBtn");
        rst->setText("↺");
        rst->setToolTip("Reset axis vector");
        rst->setFixedSize(18, 20);
        connect(rst, &QToolButton::clicked, this, [this, &sx, &sy, &sz, resetVal]() {
            sx->setValue(resetVal);
            sy->setValue(resetVal);
            sz->setValue(resetVal);
            onApplyEntityInspector();
        });
        row->addWidget(makeAxisTag(parent, "X", "tagX"));
        row->addWidget(sx, 1);
        row->addWidget(makeAxisTag(parent, "Y", "tagY"));
        row->addWidget(sy, 1);
        row->addWidget(makeAxisTag(parent, "Z", "tagZ"));
        row->addWidget(sz, 1);
        row->addWidget(rst);
        return row;
    };

    trForm->addRow("Location:", makeXyzRow(p1, m_selPosX, m_selPosY, m_selPosZ, -500, 500, 0.25, 0.0));
    trForm->addRow("Rotation°:", makeXyzRow(p1, m_selRotYaw, m_selRotPitch, m_selRotRoll, -180, 180, 5.0, 0.0));
    trForm->addRow("Scale:", makeXyzRow(p1, m_selScaleX, m_selScaleY, m_selScaleZ, 0.05, 100, 0.25, 1.0));

    for (auto* sp : {m_selPosX, m_selPosY, m_selPosZ, m_selRotYaw, m_selRotPitch, m_selRotRoll, m_selScaleX, m_selScaleY, m_selScaleZ}) {
        connect(sp, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) {
            if (m_uiUpdateDepth > 0 || m_selection.type != EditorSelType::Entity) return;
            rmj_map* map = rmj_engine_get_map(m_engine);
            int idx = findEntityIndexById(map, m_selection.id);
            if (idx < 0) return;
            if (!m_hasScrubSnap || m_scrubEntityId != m_selection.id) {
                m_scrubBeforeSnap = snapshotFromEntity(map->entities[idx]);
                m_scrubEntityId = m_selection.id;
                m_hasScrubSnap = true;
            }
            rmj_map_entity& ent = map->entities[idx];
            ent.pos = rmj_v3((f32)m_selPosX->value(), (f32)m_selPosY->value(), (f32)m_selPosZ->value());
            ent.rot = eulerDegToQuat(m_selRotYaw->value(), m_selRotPitch->value(), m_selRotRoll->value());
            ent.scale = rmj_v3((f32)m_selScaleX->value(), (f32)m_selScaleY->value(), (f32)m_selScaleZ->value());
            rmj_map_sync_entity_to_physics_ex(map, &ent, rmj_engine_get_physics(m_engine));
            rmj_engine_mark_scene_dirty(m_engine);
            if (m_viewport) m_viewport->requestRedraw(1);
        });
        connect(sp, &QDoubleSpinBox::editingFinished, this, &MainWindow::onApplyEntityInspector);
    }

    QFormLayout* physForm = nullptr;
    m_secPhysics = makeCollapsibleSection(p1, "Physics + Mobility", &physForm, true);
    p1v->addWidget(m_secPhysics);
    m_selStaticCheck = new QCheckBox("Static (Fixed)", p1);
    m_selStaticCheck->setToolTip("Static mobility (uncheck for Movable / Dynamic)");
    m_selHasPhysCheck = new QCheckBox("Simulate Collision", p1);
    m_selHasPhysCheck->setToolTip("Simulate rigid-body collision & gravity");
    m_selMassSpin = makeAxisSpin(p1, nullptr, 0.1, 1000.0, 0.5);
    m_selRestSpin = makeAxisSpin(p1, nullptr, 0.0, 1.0, 0.05);
    m_selFrictionSpin = makeAxisSpin(p1, nullptr, 0.0, 2.0, 0.05);
    auto* rfRow = new QHBoxLayout();
    rfRow->setSpacing(4);
    rfRow->addWidget(new QLabel("Bounce", p1));
    rfRow->addWidget(m_selRestSpin, 1);
    rfRow->addWidget(new QLabel("Friction", p1));
    rfRow->addWidget(m_selFrictionSpin, 1);
    physForm->addRow("Mobility:", m_selStaticCheck);
    physForm->addRow("Collider:", m_selHasPhysCheck);
    physForm->addRow("Mass (kg):", m_selMassSpin);
    physForm->addRow("Surface:", rfRow);
    connect(m_selStaticCheck,  &QCheckBox::toggled, this, &MainWindow::onApplyEntityInspector);
    connect(m_selHasPhysCheck, &QCheckBox::toggled, this, &MainWindow::onApplyEntityInspector);
    connect(m_selMassSpin, &QDoubleSpinBox::editingFinished, this, &MainWindow::onApplyEntityInspector);
    connect(m_selRestSpin, &QDoubleSpinBox::editingFinished, this, &MainWindow::onApplyEntityInspector);
    connect(m_selFrictionSpin, &QDoubleSpinBox::editingFinished, this, &MainWindow::onApplyEntityInspector);

    QFormLayout* matForm = nullptr;
    m_secMaterial = makeCollapsibleSection(p1, "PBR Material + Textures (GGX)", &matForm, true);
    p1v->addWidget(m_secMaterial);
    auto* matRow = new QHBoxLayout();
    matRow->setSpacing(4);
    m_selMatCombo = new QComboBox(p1);
    m_selMatCombo->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    m_selMatCombo->setMinimumWidth(60);
    auto* uniqBtn = new QPushButton("+ Unique", p1);
    uniqBtn->setToolTip("Clone into a unique material slot for this entity alone");
    connect(uniqBtn, &QPushButton::clicked, this, &MainWindow::onMakeMaterialUnique);
    matRow->addWidget(m_selMatCombo, 1);
    matRow->addWidget(uniqBtn);
    matForm->addRow("Slot:", matRow);

    connect(m_selMatCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
        if (m_uiUpdateDepth > 0) return;
        onApplyEntityInspector();
        populateInspectorForSelection();
    });

    m_matColorBtn = new QPushButton("Base Albedo", p1);
    m_matColorBtn->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    m_matColorBtn->setMinimumWidth(60);
    connect(m_matColorBtn, &QPushButton::clicked, this, &MainWindow::onPickMaterialColor);
    matForm->addRow("Albedo:", m_matColorBtn);

    auto* rRow = new QHBoxLayout();
    m_matRoughSlider = new QSlider(Qt::Horizontal, p1);
    m_matRoughSlider->setRange(5, 100);
    m_matRoughLabel = new QLabel("0.50", p1);
    m_matRoughLabel->setMinimumWidth(34);
    rRow->addWidget(m_matRoughSlider, 1); rRow->addWidget(m_matRoughLabel);
    matForm->addRow("Roughness:", rRow);

    auto* mRow = new QHBoxLayout();
    m_matMetalSlider = new QSlider(Qt::Horizontal, p1);
    m_matMetalSlider->setRange(0, 100);
    m_matMetalLabel = new QLabel("0.00", p1);
    m_matMetalLabel->setMinimumWidth(34);
    mRow->addWidget(m_matMetalSlider, 1); mRow->addWidget(m_matMetalLabel);
    matForm->addRow("Metallic:", mRow);

    auto* aoTransRow = new QHBoxLayout();
    aoTransRow->setSpacing(4);
    m_matIorSpin = makeAxisSpin(p1, nullptr, 1.0, 3.0, 0.05);
    m_matTransmissionSpin = makeAxisSpin(p1, nullptr, 0.0, 1.0, 0.05);
    aoTransRow->addWidget(new QLabel("IOR", p1));
    aoTransRow->addWidget(m_matIorSpin, 1);
    aoTransRow->addWidget(new QLabel("Trans", p1));
    aoTransRow->addWidget(m_matTransmissionSpin, 1);
    matForm->addRow("Refraction:", aoTransRow);

    auto* uvRow = new QHBoxLayout();
    uvRow->setSpacing(3);
    m_matUvScaleX = makeAxisSpin(p1, "axisX", 0.1, 50.0, 0.25);
    m_matUvScaleY = makeAxisSpin(p1, "axisY", 0.1, 50.0, 0.25);
    uvRow->addWidget(makeAxisTag(p1, "U", "tagX"));
    uvRow->addWidget(m_matUvScaleX, 1);
    uvRow->addWidget(makeAxisTag(p1, "V", "tagY"));
    uvRow->addWidget(m_matUvScaleY, 1);
    matForm->addRow("UV Tiling:", uvRow);

    auto* emRow = new QHBoxLayout();
    emRow->setSpacing(2);
    m_matEmitR = makeAxisSpin(p1, "axisX", 0.0, 25.0, 0.5);
    m_matEmitG = makeAxisSpin(p1, "axisY", 0.0, 25.0, 0.5);
    m_matEmitB = makeAxisSpin(p1, "axisZ", 0.0, 25.0, 0.5);
    emRow->addWidget(makeAxisTag(p1, "R", "tagX")); emRow->addWidget(m_matEmitR, 1);
    emRow->addWidget(makeAxisTag(p1, "G", "tagY")); emRow->addWidget(m_matEmitG, 1);
    emRow->addWidget(makeAxisTag(p1, "B", "tagZ")); emRow->addWidget(m_matEmitB, 1);
    matForm->addRow("HDR Emit:", emRow);

    auto* presetRow = new QHBoxLayout();
    presetRow->setSpacing(4);
    m_matPresetCombo = new QComboBox(p1);
    m_matPresetCombo->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    m_matPresetCombo->setMinimumWidth(60);
    for (int p = 0; p < 7; ++p) {
        rmj_tex_preset tp = (rmj_tex_preset)p;
        m_matPresetCombo->addItem(QString::fromUtf8(rmj_tex_preset_name(tp)), p);
    }
    auto* applyPresetBtn = new QPushButton("Apply", p1);
    connect(applyPresetBtn, &QPushButton::clicked, this, &MainWindow::onApplyPbrTexturePreset);
    presetRow->addWidget(m_matPresetCombo, 1);
    presetRow->addWidget(applyPresetBtn);
    matForm->addRow("Tex Preset:", presetRow);

    static const char* kTexSlotLabels[5] = {
        "Albedo Map:", "Normal Map:", "Metal/Rough:", "AO Map:", "Emissive:"
    };
    for (int s = 0; s < 5; ++s) {
        auto* tRow = new QHBoxLayout();
        tRow->setSpacing(4);
        rmj_tex_channel_kind chan = (rmj_tex_channel_kind)s;
        m_matTexBtns[s] = new QPushButton("None (Assign...)", p1);
        m_matTexBtns[s]->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        m_matTexBtns[s]->setMinimumWidth(60);
        m_matTexBtns[s]->setIconSize(QSize(16, 16));
        connect(m_matTexBtns[s], &QPushButton::clicked, this, [this, chan]() {
            onPickTextureSlot(chan);
        });
        auto* clrBtn = new QToolButton(p1);
        clrBtn->setObjectName("tinyIconBtn");
        clrBtn->setText("×");
        clrBtn->setFixedSize(20, 22);
        clrBtn->setToolTip("Clear Texture Slot");
        connect(clrBtn, &QToolButton::clicked, this, [this, chan]() {
            onClearTextureSlot(chan);
        });
        tRow->addWidget(m_matTexBtns[s], 1);
        tRow->addWidget(clrBtn);
        matForm->addRow(kTexSlotLabels[s], tRow);
    }

    connect(m_matRoughSlider, &QSlider::valueChanged, this, &MainWindow::onApplyMaterialEdits);
    connect(m_matMetalSlider, &QSlider::valueChanged, this, &MainWindow::onApplyMaterialEdits);
    for (auto* msp : {m_matEmitR, m_matEmitG, m_matEmitB, m_matIorSpin,
                      m_matTransmissionSpin, m_matUvScaleX, m_matUvScaleY}) {
        connect(msp, &QDoubleSpinBox::editingFinished, this, &MainWindow::onApplyMaterialEdits);
    }

    auto* delEntBtn = new QPushButton("Delete This Actor (Del)", p1);
    delEntBtn->setObjectName("dangerBtn");
    connect(delEntBtn, &QPushButton::clicked, this, &MainWindow::onDeleteSelected);
    p1v->addWidget(delEntBtn);
    p1v->addStretch(1);
    m_detailsStack->addWidget(p1);

    /* Page 2: Point Light Details */
    auto* p2 = new QWidget(m_detailsStack);
    auto* p2v = new QVBoxLayout(p2);
    p2v->setContentsMargins(6, 6, 6, 6);
    QFormLayout* lf = nullptr;
    p2v->addWidget(makeCollapsibleSection(p2, "Point Light Component", &lf, true));
    m_lightTitleLabel = new QLabel("Point Light", p2);
    lf->addRow("Actor:", m_lightTitleLabel);

    auto* lpRow = new QHBoxLayout();
    lpRow->setSpacing(3);
    m_lightPosX = makeAxisSpin(p2, "axisX", -500, 500, 0.25);
    m_lightPosY = makeAxisSpin(p2, "axisY", -500, 500, 0.25);
    m_lightPosZ = makeAxisSpin(p2, "axisZ", -500, 500, 0.25);
    lpRow->addWidget(makeAxisTag(p2, "X", "tagX")); lpRow->addWidget(m_lightPosX, 1);
    lpRow->addWidget(makeAxisTag(p2, "Y", "tagY")); lpRow->addWidget(m_lightPosY, 1);
    lpRow->addWidget(makeAxisTag(p2, "Z", "tagZ")); lpRow->addWidget(m_lightPosZ, 1);
    lf->addRow("Location:", lpRow);

    m_lightColorBtn = new QPushButton("Light Color", p2);
    connect(m_lightColorBtn, &QPushButton::clicked, this, &MainWindow::onPickLightColor);
    lf->addRow("Color:", m_lightColorBtn);

    m_lightIntensitySpin = makeAxisSpin(p2, nullptr, 0.0, 500.0, 2.0);
    m_lightRadiusSpin    = makeAxisSpin(p2, nullptr, 0.05, 50.0, 0.25);
    m_lightDisableShadowsCheck = new QCheckBox("Disable Shadows", p2);
    m_lightDisableShadowsCheck->setToolTip("Skip 6-face point-light shadow atlas for this light");
    lf->addRow("Intensity (lm):", m_lightIntensitySpin);
    lf->addRow("Source Radius:", m_lightRadiusSpin);
    lf->addRow("Shadows:", m_lightDisableShadowsCheck);
    for (auto* s : {m_lightPosX, m_lightPosY, m_lightPosZ, m_lightIntensitySpin, m_lightRadiusSpin}) {
        connect(s, &QDoubleSpinBox::editingFinished, this, &MainWindow::onApplyLightEdits);
    }
    connect(m_lightDisableShadowsCheck, &QCheckBox::toggled, this, &MainWindow::onApplyLightEdits);

    auto* delLightBtn = new QPushButton("Delete Point Light (Del)", p2);
    delLightBtn->setObjectName("dangerBtn");
    connect(delLightBtn, &QPushButton::clicked, this, &MainWindow::onDeleteSelected);
    p2v->addWidget(delLightBtn);
    p2v->addStretch(1);
    m_detailsStack->addWidget(p2);

    /* Page 3: AI NPC Details */
    auto* p3 = new QWidget(m_detailsStack);
    auto* p3v = new QVBoxLayout(p3);
    p3v->setContentsMargins(6, 6, 6, 6);
    QFormLayout* nf = nullptr;
    p3v->addWidget(makeCollapsibleSection(p3, "AI NPC Agent", &nf, true));
    m_npcTitleLabel = new QLabel("NPC", p3);
    m_npcLiveStatsLabel = new QLabel("-", p3);
    m_npcLiveStatsLabel->setWordWrap(true);
    nf->addRow("Agent:", m_npcTitleLabel);

    auto* npRow = new QHBoxLayout();
    npRow->setSpacing(3);
    m_npcPosX = makeAxisSpin(p3, "axisX", -500, 500, 0.25);
    m_npcPosY = makeAxisSpin(p3, "axisY", -500, 500, 0.25);
    m_npcPosZ = makeAxisSpin(p3, "axisZ", -500, 500, 0.25);
    npRow->addWidget(makeAxisTag(p3, "X", "tagX")); npRow->addWidget(m_npcPosX, 1);
    npRow->addWidget(makeAxisTag(p3, "Y", "tagY")); npRow->addWidget(m_npcPosY, 1);
    npRow->addWidget(makeAxisTag(p3, "Z", "tagZ")); npRow->addWidget(m_npcPosZ, 1);
    nf->addRow("Location:", npRow);
    m_npcYawSpin = makeAxisSpin(p3, nullptr, -180, 180, 5.0);
    nf->addRow("Facing Yaw°:", m_npcYawSpin);
    nf->addRow("Live AI:", m_npcLiveStatsLabel);
    for (auto* s : {m_npcPosX, m_npcPosY, m_npcPosZ, m_npcYawSpin}) {
        connect(s, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MainWindow::onApplyNpcEdits);
    }

    auto* delNpcBtn = new QPushButton("Remove This NPC (Del)", p3);
    delNpcBtn->setObjectName("dangerBtn");
    connect(delNpcBtn, &QPushButton::clicked, this, &MainWindow::onDeleteNpcDirect);
    p3v->addWidget(delNpcBtn);
    p3v->addStretch(1);
    m_detailsStack->addWidget(p3);

    /* Page 4: Terrain Heightfield Details */
    auto* p4 = new QWidget(m_detailsStack);
    auto* p4v = new QVBoxLayout(p4);
    p4v->setContentsMargins(6, 6, 6, 6);
    QFormLayout* tf4 = nullptr;
    p4v->addWidget(makeCollapsibleSection(p4, "Landscape Terrain Heightfield", &tf4, true));
    m_terrainInfoLabel = new QLabel("Heightfield Mesh", p4);
    tf4->addRow("Mesh:", m_terrainInfoLabel);
    auto* rmTerrBtn = new QPushButton("Remove Terrain Heightfield (Del)", p4);
    rmTerrBtn->setObjectName("dangerBtn");
    connect(rmTerrBtn, &QPushButton::clicked, this, &MainWindow::onClearTerrain);
    p4v->addWidget(rmTerrBtn);
    p4v->addStretch(1);
    m_detailsStack->addWidget(p4);

    detScroll->setWidget(m_detailsStack);
    m_rightTabs->addTab(detailsHost, "Details");

    /* TAB 2: World Settings (Sun / CSM / HDR / Path Tracer / Gravity / Landscape) */
    auto* worldScroll = new QScrollArea(m_rightTabs);
    worldScroll->setWidgetResizable(true);
    worldScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    worldScroll->setFrameShape(QFrame::NoFrame);
    auto* worldTab = new QWidget(worldScroll);
    auto* wv = new QVBoxLayout(worldTab);
    wv->setSpacing(8);

    QFormLayout* sf = nullptr;
    wv->addWidget(makeCollapsibleSection(worldTab, "Directional Sun + Cascaded Shadow Maps", &sf, true));
    auto* todRow = new QHBoxLayout();
    m_todSlider = new QSlider(Qt::Horizontal, worldTab);
    m_todSlider->setRange(0, 240);
    m_todSlider->setValue(140);
    m_todLabel = new QLabel("14:00", worldTab);
    connect(m_todSlider, &QSlider::valueChanged, this, &MainWindow::onTimeOfDayChanged);
    todRow->addWidget(m_todSlider, 1); todRow->addWidget(m_todLabel);
    sf->addRow("Time of Day:", todRow);

    auto* siRow = new QHBoxLayout();
    m_sunIntSlider = new QSlider(Qt::Horizontal, worldTab);
    m_sunIntSlider->setRange(0, 100);
    m_sunIntSlider->setValue(32);
    m_sunIntLabel = new QLabel("3.2", worldTab);
    connect(m_sunIntSlider, &QSlider::valueChanged, this, &MainWindow::onSunIntensityChanged);
    siRow->addWidget(m_sunIntSlider, 1); siRow->addWidget(m_sunIntLabel);
    sf->addRow("Sun Intensity:", siRow);

    auto* azRow = new QHBoxLayout();
    m_sunAzimuthSlider = new QSlider(Qt::Horizontal, worldTab);
    m_sunAzimuthSlider->setRange(0, 360);
    m_sunAzimuthSlider->setValue(25);
    m_sunAzimuthLabel = new QLabel("25°", worldTab);
    connect(m_sunAzimuthSlider, &QSlider::valueChanged, this, [this](int val) {
        if (m_sunAzimuthLabel) m_sunAzimuthLabel->setText(QString("%1°").arg(val));
        onAtmosphereSettingsChanged();
    });
    azRow->addWidget(m_sunAzimuthSlider, 1); azRow->addWidget(m_sunAzimuthLabel);
    sf->addRow("Sun Azimuth:", azRow);

    auto* fogRow = new QHBoxLayout();
    m_fogSlider = new QSlider(Qt::Horizontal, worldTab);
    m_fogSlider->setRange(0, 100);
    m_fogSlider->setValue(24);
    m_fogLabel = new QLabel("0.012", worldTab);
    connect(m_fogSlider, &QSlider::valueChanged, this, [this](int val) {
        if (m_fogLabel) m_fogLabel->setText(QString::number((double)val * 0.0005, 'f', 3));
        onAtmosphereSettingsChanged();
    });
    fogRow->addWidget(m_fogSlider, 1); fogRow->addWidget(m_fogLabel);
    sf->addRow("Atmospheric Fog:", fogRow);

    auto* cldRow = new QHBoxLayout();
    m_cloudSlider = new QSlider(Qt::Horizontal, worldTab);
    m_cloudSlider->setRange(0, 100);
    m_cloudSlider->setValue(45);
    m_cloudLabel = new QLabel("45%", worldTab);
    connect(m_cloudSlider, &QSlider::valueChanged, this, [this](int val) {
        if (m_cloudLabel) m_cloudLabel->setText(QString("%1%").arg(val));
        onAtmosphereSettingsChanged();
    });
    cldRow->addWidget(m_cloudSlider, 1); cldRow->addWidget(m_cloudLabel);
    sf->addRow("Volumetric Clouds:", cldRow);

    m_autoDayCycleCheck = new QCheckBox("Enable Dynamic Day/Night Cycle", worldTab);
    connect(m_autoDayCycleCheck, &QCheckBox::toggled, this, [this](bool) { onAtmosphereSettingsChanged(); });
    sf->addRow("Auto Sun Cycle:", m_autoDayCycleCheck);

    m_csmLambdaSpin = makeAxisSpin(worldTab, nullptr, 0.10, 0.95, 0.05);
    m_csmLambdaSpin->setValue(0.65);
    m_csmLambdaSpin->setToolTip("Practical CSM cascade split blend (0.1 linear .. 0.95 logarithmic)");
    connect(m_csmLambdaSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double v) {
        rmj_rhi* rhi = rmj_engine_get_rhi(m_engine);
        if (rhi) rmj_rhi_set_csm_params(rhi, (f32)v, 0.0025f);
        if (m_viewport) m_viewport->requestRedraw(2);
    });
    sf->addRow("CSM Split Lambda:", m_csmLambdaSpin);

    m_csmTelemetryLabel = new QLabel("-", worldTab);
    m_csmTelemetryLabel->setWordWrap(true);
    sf->addRow("CSM Splits:", m_csmTelemetryLabel);

    QFormLayout* owf = nullptr;
    wv->addWidget(makeCollapsibleSection(worldTab, "Open World & Multi-Level Streaming", &owf, true));
    m_worldBiomeCombo = new QComboBox(worldTab);
    m_worldBiomeCombo->addItem("Alpine Valley (Forest + River)", 0);
    m_worldBiomeCombo->addItem("Desert Dunes (Canyons + Bridges)", 1);
    m_worldBiomeCombo->addItem("Cyber City (Towers + Neon Ramps)", 2);
    m_worldBiomeCombo->addItem("Stunt Proving Grounds (Loops + Hills)", 3);
    owf->addRow("World Biome:", m_worldBiomeCombo);

    m_worldSizeCombo = new QComboBox(worldTab);
    m_worldSizeCombo->addItem("Small (48x48 · 115m)", 48);
    m_worldSizeCombo->addItem("Medium (80x80 · 256m)", 80);
    m_worldSizeCombo->addItem("Huge (128x128 · 512m)", 128);
    m_worldSizeCombo->setCurrentIndex(1);
    owf->addRow("World Extent:", m_worldSizeCombo);

    auto* owBtnsRow = new QHBoxLayout();
    auto* genWorldBtn = new QPushButton("Generate World", worldTab);
    genWorldBtn->setStyleSheet("background-color: #0284c7; color: #ffffff; font-weight: 700;");
    auto* streamLvlBtn = new QPushButton("Stream Sub-Level...", worldTab);
    connect(genWorldBtn, &QPushButton::clicked, this, [this]() {
        static const char* kBiomes[4] = {"alpine_valley", "desert_dunes", "cyber_city", "proving_grounds"};
        u32 biome = (u32)m_worldBiomeCombo->currentData().toUInt();
        u32 gs = (u32)m_worldSizeCombo->currentData().toUInt();
        f32 cs = (gs >= 128u) ? 4.0f : (gs >= 80u ? 3.2f : 2.4f);
        onBuildOpenWorld(QString::fromUtf8(kBiomes[biome < 4u ? biome : 0u]), gs, cs, biome);
    });
    connect(streamLvlBtn, &QPushButton::clicked, this, &MainWindow::onStreamSubLevel);
    owBtnsRow->addWidget(genWorldBtn);
    owBtnsRow->addWidget(streamLvlBtn);
    owf->addRow("Level Actions:", owBtnsRow);

    QFormLayout* hf = nullptr;
    wv->addWidget(makeCollapsibleSection(worldTab, "HDR Post-Process + Path Tracer", &hf, true));
    m_tonemapCombo = new QComboBox(worldTab);
    m_tonemapCombo->addItem("ACES Filmic (UE5 Default)", RMJ_TONEMAP_ACES_FILMIC);
    m_tonemapCombo->addItem("Reinhard", RMJ_TONEMAP_REINHARD);
    m_tonemapCombo->addItem("Linear Clamp", RMJ_TONEMAP_NONE);
    connect(m_tonemapCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MainWindow::onTonemapChanged);
    hf->addRow("Tonemapper:", m_tonemapCombo);

    auto* exRow = new QHBoxLayout();
    m_exposureSlider = new QSlider(Qt::Horizontal, worldTab);
    m_exposureSlider->setRange(20, 400);
    m_exposureSlider->setValue(100);
    m_exposureLabel = new QLabel("1.00 EV", worldTab);
    connect(m_exposureSlider, &QSlider::valueChanged, this, &MainWindow::onExposureChanged);
    exRow->addWidget(m_exposureSlider, 1); exRow->addWidget(m_exposureLabel);
    hf->addRow("Exposure:", exRow);

    auto* ptRow = new QHBoxLayout();
    m_ptBouncesSlider = new QSlider(Qt::Horizontal, worldTab);
    m_ptBouncesSlider->setRange(1, 8);
    m_ptBouncesSlider->setValue(2);
    auto* ptLbl = new QLabel("2 bounces", worldTab);
    connect(m_ptBouncesSlider, &QSlider::valueChanged, this, [this, ptLbl](int v) {
        ptLbl->setText(QString("%1 bounces").arg(v));
        rmj_rhi* rhi = rmj_engine_get_rhi(m_engine);
        if (rhi) rmj_rhi_set_pt_bounces(rhi, (u32)v);
        if (m_viewport) m_viewport->requestRedraw(2);
    });
    ptRow->addWidget(m_ptBouncesSlider, 1); ptRow->addWidget(ptLbl);
    hf->addRow("PT GI Bounces:", ptRow);

    m_hdrTelemetryLabel = new QLabel("-", worldTab);
    hf->addRow("HDR Luminance:", m_hdrTelemetryLabel);

    QFormLayout* ef = nullptr;
    wv->addWidget(makeCollapsibleSection(worldTab, "World Physics + Landscape", &ef, true));
    auto* grRow = new QHBoxLayout();
    m_gravSlider = new QSlider(Qt::Horizontal, worldTab);
    m_gravSlider->setRange(-250, 50);
    m_gravSlider->setValue(-98);
    m_gravLabel = new QLabel("-9.81 m/s²", worldTab);
    connect(m_gravSlider, &QSlider::valueChanged, this, &MainWindow::onGravityChanged);
    grRow->addWidget(m_gravSlider, 1); grRow->addWidget(m_gravLabel);
    ef->addRow("Gravity Y:", grRow);

    auto* terrRow = new QHBoxLayout();
    auto* mkTerrBtn = new QPushButton("Build Hills Terrain", worldTab);
    auto* clTerrBtn = new QPushButton("Remove Terrain", worldTab);
    connect(mkTerrBtn, &QPushButton::clicked, this, &MainWindow::onRebuildTerrain);
    connect(clTerrBtn, &QPushButton::clicked, this, &MainWindow::onClearTerrain);
    terrRow->addWidget(mkTerrBtn); terrRow->addWidget(clTerrBtn);
    ef->addRow("Terrain:", terrRow);

    wv->addStretch(1);
    worldScroll->setWidget(worldTab);
    m_rightTabs->addTab(worldScroll, "World Settings");

    m_detailsDock->setWidget(m_rightTabs);
}

void MainWindow::setupBottomDrawerDock() {
    m_bottomDock = new QDockWidget("CONTENT DRAWER · OUTPUT LOG · PROFILER", m_levelWindow);
    m_bottomDock->setMinimumHeight(185);
    m_bottomTabs = new QTabWidget(m_bottomDock);

    /* BOTTOM TAB 0: UE5 Content Drawer */
    auto* cdTab = new QWidget(m_bottomTabs);
    auto* cdH = new QHBoxLayout(cdTab);
    cdH->setContentsMargins(6, 6, 6, 6);
    cdH->setSpacing(8);

    m_contentCategories = new QListWidget(cdTab);
    m_contentCategories->setMaximumWidth(185);
    m_contentCategories->addItem("Materials & Presets");
    m_contentCategories->addItem("Meshes & Primitives");
    m_contentCategories->addItem("Textures (PNG/TGA/PBR)");
    m_contentCategories->addItem("Saved Maps (.rmjmap)");
    m_contentCategories->addItem("GLSL Shaders (shaders/)");
    m_contentCategories->setCurrentRow(0);
    connect(m_contentCategories, &QListWidget::currentRowChanged, this, &MainWindow::onContentCategoryChanged);
    cdH->addWidget(m_contentCategories);

    auto* rightV = new QVBoxLayout();
    auto* fRow = new QHBoxLayout();
    m_contentFilter = new QLineEdit(cdTab);
    m_contentFilter->setPlaceholderText("Filter Content Browser (Double-Click or Drag onto 3D Viewport to apply / spawn)...");
    m_contentFilter->setClearButtonEnabled(true);
    connect(m_contentFilter, &QLineEdit::textChanged, this, [this]() { refreshContentBrowser(); });
    fRow->addWidget(m_contentFilter, 1);

    auto* applyAssetBtn = new QPushButton("Use Selected Asset", cdTab);
    applyAssetBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Command, QColor(147, 197, 253)));
    connect(applyAssetBtn, &QPushButton::clicked, this, [this]() {
        if (m_contentItems->currentItem()) onContentItemActivated(m_contentItems->currentItem());
    });
    fRow->addWidget(applyAssetBtn);
    rightV->addLayout(fRow);

    m_contentItems = new ContentAssetListWidget(cdTab);
    m_contentItems->setObjectName("cardGrid");
    m_contentItems->setViewMode(QListView::IconMode);
    m_contentItems->setResizeMode(QListView::Adjust);
    m_contentItems->setMovement(QListView::Static);
    m_contentItems->setIconSize(QSize(44, 44));
    m_contentItems->setSpacing(6);
    m_contentItems->setGridSize(QSize(136, 94));
    m_contentItems->setWordWrap(true);
    m_contentItems->setTextElideMode(Qt::ElideRight);
    connect(m_contentItems, &QListWidget::itemDoubleClicked, this, &MainWindow::onContentItemActivated);
    rightV->addWidget(m_contentItems, 1);
    cdH->addLayout(rightV, 1);
    m_bottomTabs->addTab(cdTab, "Content Drawer (Ctrl+Space)");

    /* BOTTOM TAB 1: Output Log */
    auto* logTab = new QWidget(m_bottomTabs);
    auto* lv = new QVBoxLayout(logTab);
    lv->setContentsMargins(6, 6, 6, 6);
    m_console = new QPlainTextEdit(logTab);
    m_console->setReadOnly(true);
    m_console->setFont(QFont("Monospace", 9));
    lv->addWidget(m_console, 1);
    auto* clrLogBtn = new QPushButton("Clear Output Log", logTab);
    connect(clrLogBtn, &QPushButton::clicked, m_console, &QPlainTextEdit::clear);
    lv->addWidget(clrLogBtn, 0, Qt::AlignRight);
    m_bottomTabs->addTab(logTab, "Output Log");

    /* BOTTOM TAB 2: Full Telemetry Profiler (24 Zones, 10 Memory Tags, Culling) */
    auto* profScroll = new QScrollArea(m_bottomTabs);
    profScroll->setWidgetResizable(true);
    profScroll->setFrameShape(QFrame::NoFrame);
    auto* profTab = new QWidget(profScroll);
    auto* pv = new QVBoxLayout(profTab);
    pv->setContentsMargins(8, 8, 8, 8);
    pv->setSpacing(6);

    auto* topRow = new QHBoxLayout();
    topRow->addWidget(new QLabel("Frame Budget:", profTab));
    m_budgetBar = new QProgressBar(profTab);
    m_budgetBar->setRange(0, 100);
    m_budgetBar->setValue(10);
    m_budgetBar->setFormat("0.00 / 16.67 ms");
    topRow->addWidget(m_budgetBar, 1);
    topRow->addWidget(new QLabel("Target ms:", profTab));
    m_budgetSpin = new QDoubleSpinBox(profTab);
    m_budgetSpin->setRange(1.0, 200.0);
    m_budgetSpin->setValue(16.67);
    connect(m_budgetSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MainWindow::onBudgetChanged);
    topRow->addWidget(m_budgetSpin);
    pv->addLayout(topRow);

    m_profZonesLabel = new QLabel("Zones: idle", profTab);
    m_profZonesLabel->setWordWrap(true);
    m_profZonesLabel->setStyleSheet("font-family: monospace; font-size: 11px; color: #cbd5e1;");
    m_memoryStatsLabel = new QLabel("Memory: -", profTab);
    m_memoryStatsLabel->setWordWrap(true);
    m_memoryStatsLabel->setStyleSheet("font-family: monospace; font-size: 11px; color: #93c5fd;");
    m_gpuCapsLabel = new QLabel("GPU: -", profTab);
    m_gpuCapsLabel->setWordWrap(true);
    m_gpuCapsLabel->setStyleSheet("font-family: monospace; font-size: 11px; color: #94a3b8;");
    pv->addWidget(m_profZonesLabel);
    pv->addWidget(m_memoryStatsLabel);
    pv->addWidget(m_gpuCapsLabel);
    pv->addStretch(1);
    profScroll->setWidget(profTab);
    m_bottomTabs->addTab(profScroll, "Profiler · Stats");

    m_bottomDock->setWidget(m_bottomTabs);
    refreshContentBrowser();

    /* =====================================================================
     * UE5 TOP-LEVEL MAJOR DOCUMENT TABS (Full-Height Asset Editors on m_workspaceTabs)
     * Index 0 = Level Editor (already added)
     * Index 1 = Static Mesh (Modeling)
     * Index 2 = Material Graph
     * Index 3 = Character Rig Creator
     * Index 4 = Particle FX
     * Index 5 = Code & Shaders IDE
     * Index 6 = Physics & AI Studio
     * ===================================================================== */
    m_meshMakerPanel = new rmj_ui::MeshMakerPanel(m_workspaceTabs);
    m_meshMakerPanel->setCompileCallback([this](const rmj_ui::ProceduralMeshRequest& req) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map) return;

        u32 cmId = rmj_map_add_mesh(map, &req.mesh);
        if (cmId == 0U) {
            logMessage("Mesh Maker failed: custom mesh bank capacity reached or empty mesh.");
            return;
        }
        if (req.lodChainMode >= 1) rmj_map_generate_mesh_lod(map, cmId, 0.50f);
        if (req.lodChainMode >= 2) rmj_map_generate_mesh_lod(map, cmId, 0.25f);

        u32 assignMatId = 0;
        if (map->material_count == 0) {
            rmj_material defMat{};
            defMat.albedo = {0.72f, 0.74f, 0.78f};
            defMat.roughness = 0.45f;
            defMat.ior = 1.5f;
            rmj_map_add_material(map, &defMat);
        }
        if (req.materialPresetIdx > 0 && req.materialPresetIdx <= (int)RMJ_ARRAY_COUNT(kMaterialPresets)) {
            const auto& mp = kMaterialPresets[req.materialPresetIdx - 1];
            rmj_material newMat{};
            std::snprintf(newMat.name, sizeof(newMat.name), "%s", mp.name);
            newMat.albedo = mp.albedo;
            newMat.roughness = mp.roughness;
            newMat.metallic = mp.metallic;
            newMat.uv_scale = rmj_vec2{1.0f, 1.0f};
            newMat.emission = mp.emission;
            newMat.ior = mp.ior;
            assignMatId = rmj_map_add_material(map, &newMat);
        }

        const rmj_mesh_asset* cm = rmj_map_find_mesh(map, cmId);
        if (req.spawnIntoScene && cm) {
            rmj_vec3 cam{}; f32 yaw = 0.0f, pitch = 0.0f;
            rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
            rmj_vec3 fwd = {-std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
            rmj_map_entity ent{};
            QString base = req.assetName.isEmpty() ? QString("SM_Mesh") : req.assetName;
            std::snprintf(ent.name, sizeof(ent.name), "%.22s_%u", base.toUtf8().constData(), nextUniqueEntityId(map));
            ent.mesh_kind = RMJ_MESH_CUBE;
            ent.custom_mesh_id = cmId;
            ent.material_id = assignMatId;
            ent.pos = rmj_v3_add(cam, rmj_v3_scale(fwd, 5.2f));
            ent.pos.y = RMJ_MAX(ent.pos.y, 0.5f);
            ent.rot = rmj_quat_identity();
            ent.scale = rmj_v3(1.0f, 1.0f, 1.0f);
            ent.has_physics = true;
            ent.is_static = req.staticMobility;
            ent.mass = 4.5f;
            ent.restitution = 0.30f;
            ent.friction = 0.65f;
            m_undoStack->push(new CmdAddEntity(m_engine, ent, [this](EditorSelection sel) {
                selectActor(sel);
            }, QString("Compile & Spawn %1").arg(base)));
        } else {
            rmj_engine_mark_scene_dirty(m_engine);
            populateInspectorForSelection();
        }
        refreshContentBrowser();
        if (m_materialGraphPanel) m_materialGraphPanel->refreshSlots();
        if (cm) {
            logMessage(QString("Mesh Maker compiled '%1' (#%2, %3 verts, %4 tris).")
                           .arg(cm->name).arg(cmId).arg(cm->vertex_count).arg(cm->index_count / 3U));
        }
    });
    m_workspaceTabs->addTab(m_meshMakerPanel, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D, QColor(147, 197, 253)), "Static Mesh");

    /* MAJOR TAB 2: UE5 Node-Based Material Graph Editor */
    m_materialGraphPanel = new rmj_ui::MaterialGraphPanel(m_engine, m_workspaceTabs);
    m_materialGraphPanel->setApplyCallback([this](u32 slotIdx, const rmj_material& mat, bool createNewSlot) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map) return;
        if (createNewSlot || slotIdx >= map->material_count) {
            u32 newIdx = rmj_map_add_material(map, &mat);
            rmj_engine_mark_scene_dirty(m_engine);
            refreshAllPanels();
            refreshContentBrowser();
            logMessage(QString("Material Graph created slot #%1 '%2'.").arg(newIdx).arg(mat.name));
        } else {
            rmj_material before = map->materials[slotIdx];
            m_undoStack->push(new CmdEditMaterial(m_engine, slotIdx, before, mat, [this]() {
                if (m_uiUpdateDepth == 0) populateInspectorForSelection();
                refreshContentBrowser();
                if (m_materialGraphPanel) m_materialGraphPanel->refreshSlots();
                if (m_viewport) m_viewport->requestRedraw(2);
            }));
            logMessage(QString("Material Graph compiled '%1' (slot #%2) -> Scene.").arg(mat.name).arg(slotIdx));
        }
    });
    m_workspaceTabs->addTab(m_materialGraphPanel, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Shaders, QColor(56, 189, 248)), "Material Editor");

    /* MAJOR TAB 3: Character Rig & Procedural Humanoid Studio */
    m_metaHumanPanel = new rmj_ui::CharacterRigPanel(m_workspaceTabs);
    m_metaHumanPanel->setSpawnCallback([this](const rmj_ui::CharacterRigSpawnRequest& req) {
        rmj_map* map = rmj_engine_get_map(m_engine);
        if (!map) return;

        u32 cmId = rmj_map_add_mesh(map, &req.compiledMesh);
        if (cmId == 0U) {
            logMessage("Character rig compile failed: mesh asset bank full.");
            return;
        }
        rmj_material mhMat{};
        std::snprintf(mhMat.name, sizeof(mhMat.name), "M_%.22s", req.dna.name[0] ? req.dna.name : "CharacterRig");
        mhMat.albedo = {req.dna.jacket_color.x, req.dna.jacket_color.y, req.dna.jacket_color.z};
        mhMat.roughness = 0.56f;
        mhMat.metallic = 0.08f;
        mhMat.uv_scale = rmj_vec2{1.0f, 1.0f};
        mhMat.ior = 1.48f;
        u32 matId = rmj_map_add_material(map, &mhMat);

        rmj_vec3 cam{}; f32 yaw = 0.0f, pitch = 0.0f;
        rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
        rmj_vec3 fwd = {-std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
        rmj_vec3 pos = rmj_v3_add(cam, rmj_v3_scale(fwd, 4.5f));
        pos.y = RMJ_MAX(pos.y, 0.9f);

        if (req.spawnAsAiNpc) {
            rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
            rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
            if (!nw) return;
            rmj_map_npc_spawn sp{};
            std::snprintf(sp.name, sizeof(sp.name), "%.22s_%u", req.dna.name[0] ? req.dna.name : "CharacterRig", rmj_npc_count(nw) + 1);
            sp.faction = req.faction;
            sp.pos = pos;
            sp.patrol_a = pos;
            sp.patrol_b = rmj_v3_add(pos, rmj_v3(4.0f, 0.0f, 0.0f));
            rmj_map_add_npc_spawn(map, &sp);
            u32 npcId = rmj_npc_spawn(nw, &sp, phys);
            rmj_npc_set_custom_mesh(nw, npcId, cmId);
            rmj_engine_mark_scene_dirty(m_engine);
            selectActor({EditorSelType::Npc, npcId});
            refreshNpcTable();
            logMessage(QString("Compiled & Spawned Live AI Character '%1' (NPC #%2, Mesh #%3).")
                           .arg(sp.name).arg(npcId).arg(cmId));
        } else {
            rmj_map_entity ent{};
            std::snprintf(ent.name, sizeof(ent.name), "%.22s_%u", req.dna.name[0] ? req.dna.name : "CharacterRig", nextUniqueEntityId(map));
            ent.mesh_kind = RMJ_MESH_BIPED_SKINNED;
            ent.custom_mesh_id = cmId;
            ent.material_id = matId;
            ent.pos = rmj_v3(pos.x, RMJ_MAX(pos.y - 0.9f, 0.05f), pos.z);
            ent.rot = rmj_quat_identity();
            ent.scale = rmj_v3(1.0f, 1.0f, 1.0f);
            ent.has_physics = true;
            ent.is_static = true;
            ent.mass = 75.0f;
            ent.restitution = 0.2f;
            ent.friction = 0.7f;
            m_undoStack->push(new CmdAddEntity(m_engine, ent, [this](EditorSelection sel) {
                selectActor(sel);
            }, QString("Spawn Character %1").arg(ent.name)));
            logMessage(QString("Compiled & Spawned Rigged Character Actor '%1' (Mesh #%2, 7 bones).")
                           .arg(ent.name).arg(cmId));
        }
        refreshContentBrowser();
    });
    m_workspaceTabs->addTab(m_metaHumanPanel, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::NpcPawn, QColor(192, 132, 252)), "Character Rig");

    /* MAJOR TAB 4: CPU Particle FX Studio */
    if (!m_vfxManager) m_vfxManager = new rmj_ui::VfxSystemManager();
    m_vfxPanel = new rmj_ui::ParticleFxPanel(m_vfxManager, m_workspaceTabs);
    m_vfxPanel->setCallbacks(
        [this](const QString& presetId) {
            rmj_vec3 cam{}; f32 yaw = 0.0f, pitch = 0.0f;
            rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
            rmj_vec3 fwd = {-std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
            rmj_vec3 pos = rmj_v3_add(cam, rmj_v3_scale(fwd, 4.2f));
            pos.y = RMJ_MAX(pos.y, 1.2f);
            m_vfxManager->addPresetEmitter(presetId, pos);
            m_vfxPanel->refreshList();
            if (m_viewport) {
                m_viewport->requestRedraw(2);
                m_viewport->update();
            }
            logMessage(QString("Spawned Particle FX emitter '%1' at (%2, %3, %4).")
                           .arg(presetId).arg(pos.x,0,'f',1).arg(pos.y,0,'f',1).arg(pos.z,0,'f',1));
        },
        [this]() {
            if (m_viewport) {
                m_viewport->requestRedraw(1);
                m_viewport->update();
            }
        }
    );
    m_workspaceTabs->addTab(m_vfxPanel, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Shaders, QColor(251, 146, 60)), "Particle FX");

    /* MAJOR TAB 5: Code & Shaders IDE */
    m_codePanel = new rmj_ui::CodePanel(m_workspaceTabs);
    m_codePanel->setReloadShadersCallback([this]() -> bool {
        bool ok = rmj_engine_reload_shaders(m_engine);
        logMessage(ok ? "Hot-reloaded GLSL shaders cleanly." : "Shader hot-reload failed.");
        if (m_viewport) m_viewport->requestRedraw(2);
        return ok;
    });
    m_codePanel->setRestorePbrCallback([this]() {
        rmj_rhi* rhi = rmj_engine_get_rhi(m_engine);
        if (rhi) {
            rmj_rhi_set_legacy_override(rhi, false);
            rmj_engine_mark_scene_dirty(m_engine);
            if (m_viewport) m_viewport->requestRedraw(2);
            logMessage("Restored Full Clustered PBR + CSM/RayTraced Shadow pipeline.");
        }
    });
    m_workspaceTabs->addTab(m_codePanel, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Command, QColor(74, 222, 128)), "Code && Shaders");

    /* MAJOR TAB 6: Physics, Constraints & AI Factions */
    m_simPanel = new rmj_ui::SimulationPanel(m_engine, m_workspaceTabs);
    m_npcTable = m_simPanel->npcTable();
    m_physStatsLabel = m_simPanel->physStatsLabel();
    m_rayResultLabel = m_simPanel->rayLabel();
    m_debugDrawCheck = m_simPanel->debugDrawCheck();
    connect(m_simPanel->gravSlider(), &QSlider::valueChanged, this, [this](int v) {
        if (m_gravSlider && m_gravSlider->value() != v) {
            const QSignalBlocker bw(m_gravSlider);
            m_gravSlider->setValue(v);
            if (m_gravLabel) m_gravLabel->setText(QString("%1 m/s²").arg((f32)v / 10.0f, 0, 'f', 2));
        }
    });
    m_simPanel->setCallbacks(
        [this]() { onDropCrate(); },
        [this]() { onLaunchSphere(); },
        [this]() { onCameraRaycast(); },
        [this]() { onDamageSelectedNpc(); },
        [this]() { onRagdollSelectedNpc(); },
        [this]() { onBroadcastSound(); },
        [this]() { if (m_viewport) m_viewport->requestRedraw(2); },
        [this](const QString& msg) { logMessage(msg); }
    );
    m_workspaceTabs->addTab(m_simPanel, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Play, QColor(56, 189, 248)), "Physics && AI");
}

void MainWindow::focusWorkspaceTab(int tabIdx) {
    if (!m_workspaceTabs) return;
    if (tabIdx == 0) {
        m_workspaceTabs->setCurrentIndex(0);
        if (m_bottomDock && m_bottomTabs) {
            if (!m_bottomDock->isVisible()) m_bottomDock->show();
            m_bottomTabs->setCurrentIndex(0);
            if (m_contentFilter) m_contentFilter->setFocus();
        }
        return;
    }
    if (tabIdx >= 1 && tabIdx < m_workspaceTabs->count()) {
        m_workspaceTabs->setCurrentIndex(tabIdx);
        if (tabIdx == 2 && m_materialGraphPanel) m_materialGraphPanel->refreshSlots();
        if (tabIdx == 6 && m_simPanel) m_simPanel->refreshEntityCombos();
    }
}

void MainWindow::onToggleContentDrawer() {
    if (m_workspaceTabs && m_workspaceTabs->currentIndex() != 0) {
        m_workspaceTabs->setCurrentIndex(0);
    }
    if (!m_bottomDock || !m_bottomTabs) return;
    if (!m_bottomDock->isVisible()) {
        m_bottomDock->show();
        m_bottomTabs->setCurrentIndex(0);
        if (m_contentFilter) m_contentFilter->setFocus();
    } else if (m_bottomTabs->currentIndex() != 0) {
        m_bottomTabs->setCurrentIndex(0);
        if (m_contentFilter) m_contentFilter->setFocus();
    } else {
        m_bottomDock->hide();
    }
}

void MainWindow::logMessage(const QString& msg) {
    if (m_console) m_console->appendPlainText(msg);
}

void MainWindow::selectActor(EditorSelection sel) {
    m_selection = sel;
    m_viewport->setSelection(sel);
    refreshOutliner();
    populateInspectorForSelection();
}

void MainWindow::refreshAllPanels() {
    refreshOutliner();
    populateInspectorForSelection();
    refreshNpcTable();
    refreshPhysicsStats();
    refreshLightingAndHdrStats();
    refreshProfilerAndConsole();
    if (rmj_map* map = rmj_engine_get_map(m_engine)) {
        if (m_todSlider) {
            const QSignalBlocker b(m_todSlider);
            m_todSlider->setValue((int)std::round(RMJ_CLAMP(map->time_of_day_hours, 0.0f, 24.0f) * 10.0f));
        }
        if (m_sunAzimuthSlider) {
            const QSignalBlocker b(m_sunAzimuthSlider);
            int az = (int)std::round(map->sun_azimuth_deg) % 360;
            if (az < 0) az += 360;
            m_sunAzimuthSlider->setValue(az);
            if (m_sunAzimuthLabel) m_sunAzimuthLabel->setText(QString("%1°").arg(az));
        }
        if (m_fogSlider) {
            const QSignalBlocker b(m_fogSlider);
            int fv = RMJ_CLAMP((int)std::round(map->fog_density / 0.0005f), 0, 100);
            m_fogSlider->setValue(fv);
            if (m_fogLabel) m_fogLabel->setText(QString::number((double)map->fog_density, 'f', 3));
        }
        if (m_cloudSlider) {
            const QSignalBlocker b(m_cloudSlider);
            int cv = RMJ_CLAMP((int)std::round(map->cloud_coverage * 100.0f), 0, 100);
            m_cloudSlider->setValue(cv);
            if (m_cloudLabel) m_cloudLabel->setText(QString("%1%").arg(cv));
        }
        if (m_autoDayCycleCheck) {
            const QSignalBlocker b(m_autoDayCycleCheck);
            m_autoDayCycleCheck->setChecked(map->auto_day_cycle);
        }
        if (m_todSlider) onTimeOfDayChanged(m_todSlider->value());
    }
    if (m_materialGraphPanel) m_materialGraphPanel->refreshSlots();
    if (m_simPanel) m_simPanel->refreshEntityCombos();
    if (m_viewport) {
        if (!m_viewport->hasActiveVehicle()) m_viewport->autoDetectActiveVehicle();
        m_viewport->requestRedraw(2);
    }
}

void MainWindow::refreshOutliner() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    if (!map) return;

    ScopedUiLock uiLock(m_uiUpdateDepth);
    const QSignalBlocker bTree(m_outlinerTree);
    const QSignalBlocker bMat(m_selMatCombo);

    /* Keep material dropdown populated */
    {
        int prevMat = m_selMatCombo->currentIndex();
        m_selMatCombo->clear();
        for (u32 i = 0; i < map->material_count; ++i) {
            const rmj_material& m = map->materials[i];
            m_selMatCombo->addItem(
                QString("%1Slot %2 (rgb %3,%4,%5 | r=%6 m=%7)")
                    .arg(m.name[0] ? QString::fromUtf8(m.name) + QStringLiteral(" ") : QString())
                    .arg(i)
                    .arg(m.albedo.x, 0, 'f', 2)
                    .arg(m.albedo.y, 0, 'f', 2)
                    .arg(m.albedo.z, 0, 'f', 2)
                    .arg(m.roughness, 0, 'f', 2)
                    .arg(m.metallic, 0, 'f', 2),
                i
            );
        }
        if (prevMat >= 0 && prevMat < m_selMatCombo->count()) {
            m_selMatCombo->setCurrentIndex(prevMat);
        }
    }

    QString filter = m_outlinerFilter ? m_outlinerFilter->text().trimmed().toLower() : QString();
    u32 npcCnt = nw ? rmj_npc_count(nw) : 0;

    QString sig = QString("%1|%2|%3|%4|%5|%6|%7")
                      .arg(filter)
                      .arg(m_outlinerCategoryFilter)
                      .arg(map->entity_count)
                      .arg(map->light_count)
                      .arg(npcCnt)
                      .arg(map->terrain_vert_count)
                      .arg(map->custom_mesh_count);
    for (u32 i = 0; i < map->entity_count; ++i) {
        const rmj_map_entity& ent = map->entities[i];
        sig += QString(";%1:%2:%3:%4:%5").arg(ent.id).arg(ent.name).arg((int)ent.mesh_kind).arg(ent.custom_mesh_id).arg(ent.is_static ? 1 : 0);
    }
    for (u32 i = 0; i < map->light_count; ++i) {
        sig += QString(";L%1:%2:%3").arg(i).arg((int)map->lights[i].intensity).arg(map->lights[i].disable_shadows ? 1 : 0);
    }
    for (u32 i = 0; i < npcCnt; ++i) {
        const rmj_npc* npc = rmj_npc_at(nw, i);
        if (npc) sig += QString(";N%1:%2:%3").arg(npc->id).arg((int)npc->lod).arg(npc->alive ? 1 : 0);
    }

    if (sig == m_lastOutlinerSig && m_outlinerTree->topLevelItemCount() > 0) {
        if (m_sbSelLbl) {
            if (!m_selection.isValid()) {
                m_sbSelLbl->setText("Selection: None");
            } else if (m_selection.type == EditorSelType::Entity) {
                int idx = findEntityIndexById(map, m_selection.id);
                m_sbSelLbl->setText(idx >= 0 ? QString("Selected: %1").arg(map->entities[idx].name) : "Selected: Entity");
            } else if (m_selection.type == EditorSelType::Light) {
                m_sbSelLbl->setText(QString("Selected: PointLight_%1").arg(m_selection.id));
            } else if (m_selection.type == EditorSelType::Npc) {
                m_sbSelLbl->setText(QString("Selected: NPC #%1").arg(m_selection.id));
            } else {
                m_sbSelLbl->setText("Selected: Terrain");
            }
        }
        for (int t = 0; t < m_outlinerTree->topLevelItemCount(); ++t) {
            QTreeWidgetItem* top = m_outlinerTree->topLevelItem(t);
            for (int c = 0; c < top->childCount(); ++c) {
                QTreeWidgetItem* ch = top->child(c);
                EditorSelType st = (EditorSelType)ch->data(0, Qt::UserRole).toInt();
                u32 sid = ch->data(0, Qt::UserRole + 1).toUInt();
                if (st == m_selection.type && (st == EditorSelType::Terrain || sid == m_selection.id)) {
                    m_outlinerTree->setCurrentItem(ch);
                    return;
                }
            }
        }
        m_outlinerTree->setCurrentItem(nullptr);
        return;
    }
    m_lastOutlinerSig = sig;

    QHash<QString, bool> expandedState;
    for (int t = 0; t < m_outlinerTree->topLevelItemCount(); ++t) {
        QTreeWidgetItem* top = m_outlinerTree->topLevelItem(t);
        expandedState[top->text(0).section(' ', 0, 0)] = top->isExpanded();
    }
    int prevScroll = m_outlinerTree->verticalScrollBar() ? m_outlinerTree->verticalScrollBar()->value() : 0;

    m_outlinerTree->clear();
    QTreeWidgetItem* itemToSelect = nullptr;

    /* Folder 1: Geometry & Meshes */
    if (m_outlinerCategoryFilter == 0 || m_outlinerCategoryFilter == 1) {
        auto* entFolder = new QTreeWidgetItem(m_outlinerTree, {QString("Actors (%1)").arg(map->entity_count), "Folder", ""});
        entFolder->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Folder, QColor(148, 163, 184)));
        entFolder->setExpanded(expandedState.value("Actors", true));
        for (u32 i = 0; i < map->entity_count; ++i) {
            const rmj_map_entity& ent = map->entities[i];
            QString name = ent.name[0] ? QString::fromUtf8(ent.name) : QString("Actor_%1").arg(ent.id);
            if (!filter.isEmpty() && !name.toLower().contains(filter)) continue;

            QString typeStr = QString::fromUtf8(meshKindLabel(ent.mesh_kind)).replace("StaticMesh ", "");
            if (ent.custom_mesh_id > 0U) {
                const rmj_mesh_asset* cm = rmj_map_find_mesh(map, ent.custom_mesh_id);
                typeStr = cm ? QString("Custom (%1)").arg(cm->name) : QString("Custom#%1").arg(ent.custom_mesh_id);
            }

            auto* it = new QTreeWidgetItem(entFolder, {
                name,
                typeStr,
                ent.is_static ? QStringLiteral("Static") : QStringLiteral("Movable")
            });
            it->setIcon(0, rmj_ui::makeStudioIcon(
                rmj_ui::StudioIcon::Mesh3D,
                ent.custom_mesh_id > 0U ? QColor(56, 189, 248) : QColor(147, 197, 253)));
            it->setFlags(it->flags() | Qt::ItemIsUserCheckable);
            it->setCheckState(0, ent.editor_hidden ? Qt::Unchecked : Qt::Checked);
            it->setToolTip(0, ent.editor_hidden ? "Hidden in Editor Viewport (click eye box to show)" : "Visible in Editor Viewport");
            it->setData(0, Qt::UserRole, (int)EditorSelType::Entity);
            it->setData(0, Qt::UserRole + 1, (u32)ent.id);
            if (m_selection.type == EditorSelType::Entity && m_selection.id == ent.id) itemToSelect = it;
        }
    }

    /* Folder 2: Point Lights */
    if (m_outlinerCategoryFilter == 0 || m_outlinerCategoryFilter == 2) {
        auto* lightFolder = new QTreeWidgetItem(m_outlinerTree, {QString("Lights (%1)").arg(map->light_count), "Folder", ""});
        lightFolder->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Folder, QColor(251, 191, 36)));
        lightFolder->setExpanded(expandedState.value("Lights", true));
        for (u32 i = 0; i < map->light_count; ++i) {
            QString name = QString("PointLight_%1").arg(i);
            if (!filter.isEmpty() && !name.toLower().contains(filter)) continue;

            auto* it = new QTreeWidgetItem(lightFolder, {
                name,
                map->lights[i].disable_shadows ? "PtLight (NoSh)" : "PointLight",
                QString("%1 lm").arg(map->lights[i].intensity, 0, 'f', 0)
            });
            it->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::LightBulb, QColor(253, 224, 71)));
            it->setData(0, Qt::UserRole, (int)EditorSelType::Light);
            it->setData(0, Qt::UserRole + 1, i);
            if (m_selection.type == EditorSelType::Light && m_selection.id == i) itemToSelect = it;
        }
    }

    /* Folder 3: AI NPCs */
    if (m_outlinerCategoryFilter == 0 || m_outlinerCategoryFilter == 3) {
        auto* npcFolder = new QTreeWidgetItem(m_outlinerTree, {QString("AI NPCs (%1)").arg(npcCnt), "Folder", ""});
        npcFolder->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Folder, QColor(192, 132, 252)));
        npcFolder->setExpanded(expandedState.value("AI", true));
        for (u32 i = 0; i < npcCnt; ++i) {
            const rmj_npc* npc = rmj_npc_at(nw, i);
            if (!npc) continue;
            QString name = QString::fromUtf8(npc->name);
            if (!filter.isEmpty() && !name.toLower().contains(filter)) continue;

            auto* it = new QTreeWidgetItem(npcFolder, {
                name,
                factionName(npc->faction),
                npc->alive ? lodName(npc->lod) : "Dead"
            });
            it->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::NpcPawn, QColor(192, 132, 252)));
            it->setData(0, Qt::UserRole, (int)EditorSelType::Npc);
            it->setData(0, Qt::UserRole + 1, npc->id);
            if (m_selection.type == EditorSelType::Npc && m_selection.id == npc->id) itemToSelect = it;
        }
    }

    /* Folder 4: Environment / Terrain */
    if ((m_outlinerCategoryFilter == 0 || m_outlinerCategoryFilter == 1) && map->terrain_vert_count > 0) {
        QString tname = "Terrain_Heightfield";
        if (filter.isEmpty() || tname.toLower().contains(filter)) {
            auto* envFolder = new QTreeWidgetItem(m_outlinerTree, {"Environment (1)", "Folder", ""});
            envFolder->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Folder, QColor(74, 222, 128)));
            envFolder->setExpanded(expandedState.value("Environment", true));
            auto* it = new QTreeWidgetItem(envFolder, {
                tname,
                QString("%1x%2 Grid").arg(map->terrain.grid_x).arg(map->terrain.grid_z),
                "Landscape"
            });
            it->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Terrain, QColor(74, 222, 128)));
            it->setData(0, Qt::UserRole, (int)EditorSelType::Terrain);
            it->setData(0, Qt::UserRole + 1, 0U);
            if (m_selection.type == EditorSelType::Terrain) itemToSelect = it;
        }
    }

    if (itemToSelect) {
        m_outlinerTree->setCurrentItem(itemToSelect);
    } else if (m_outlinerTree->verticalScrollBar()) {
        m_outlinerTree->verticalScrollBar()->setValue(prevScroll);
    }

    if (m_sbSceneLbl) {
        m_sbSceneLbl->setText(QString("Actors: %1 | Lights: %2 | Meshes: %3")
                                  .arg(map->entity_count).arg(map->light_count).arg(map->custom_mesh_count));
    }
    if (m_sbSelLbl) {
        if (!m_selection.isValid()) {
            m_sbSelLbl->setText("Selection: None");
        } else if (m_selection.type == EditorSelType::Entity) {
            int idx = findEntityIndexById(map, m_selection.id);
            m_sbSelLbl->setText(idx >= 0 ? QString("Selected: %1").arg(map->entities[idx].name) : "Selected: Entity");
        } else if (m_selection.type == EditorSelType::Light) {
            m_sbSelLbl->setText(QString("Selected: PointLight_%1").arg(m_selection.id));
        } else if (m_selection.type == EditorSelType::Npc) {
            m_sbSelLbl->setText(QString("Selected: NPC #%1").arg(m_selection.id));
        } else {
            m_sbSelLbl->setText("Selected: Terrain");
        }
    }
    if (m_sbBackendLbl) {
        rmj_engine_stats st = rmj_engine_get_stats(m_engine);
        m_sbBackendLbl->setText(QString("%1 · %2 FPS")
                                    .arg(st.active_backend == RMJ_BACKEND_VULKAN ? "Vulkan RHI" : "OpenGL RHI")
                                    .arg(st.fps, 0, 'f', 1));
    }
}

void MainWindow::onOutlinerFilterChanged(const QString& text) {
    Q_UNUSED(text);
    refreshOutliner();
}

void MainWindow::onOutlinerItemSelected() {
    if (m_uiUpdateDepth > 0) return;
    QTreeWidgetItem* item = m_outlinerTree->currentItem();
    if (!item || !item->data(0, Qt::UserRole).isValid()) {
        m_selection = {};
        m_viewport->setSelection(m_selection);
        populateInspectorForSelection();
        return;
    }
    EditorSelType type = (EditorSelType)item->data(0, Qt::UserRole).toInt();
    u32 id = item->data(0, Qt::UserRole + 1).toUInt();
    m_selection = {type, id};
    m_viewport->setSelection(m_selection);
    populateInspectorForSelection();
}

void MainWindow::onOutlinerDoubleClicked(QTreeWidgetItem* item, int column) {
    Q_UNUSED(column);
    if (!item || !item->data(0, Qt::UserRole).isValid()) return;
    onFocusSelected();
}

void MainWindow::onOutlinerContextMenu(const QPoint& pos) {
    QTreeWidgetItem* item = m_outlinerTree->itemAt(pos);
    if (item && item->data(0, Qt::UserRole).isValid()) {
        m_outlinerTree->setCurrentItem(item);
    }
    QMenu menu(this);
    menu.addAction("Focus Camera (F)", this, &MainWindow::onFocusSelected);
    if (m_selection.type == EditorSelType::Entity) {
        menu.addAction("Duplicate Actor (Ctrl+D)", this, &MainWindow::onDuplicateSelected);
        menu.addAction("Toggle Static / Movable", this, [this]() {
            m_selStaticCheck->setChecked(!m_selStaticCheck->isChecked());
        });
    }
    menu.addSeparator();
    menu.addAction("Delete Selected (Del)", this, &MainWindow::onDeleteSelected);
    menu.addAction("Clear All Level Actors", this, &MainWindow::onClearScene);
    menu.exec(m_outlinerTree->viewport()->mapToGlobal(pos));
}

void MainWindow::onViewportSelectionPicked(EditorSelection sel) {
    selectActor(sel);
}

void MainWindow::onViewportActorDragging(EditorSelection sel) {
    m_selection = sel;
    populateInspectorForSelection();
}

void MainWindow::populateInspectorForSelection() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);

    if (m_selection.type == EditorSelType::Entity && findEntityIndexById(map, m_selection.id) >= 0) {
        m_detailsStack->setCurrentIndex(1);
        populateEntityInspector(m_selection.id);
    } else if (m_selection.type == EditorSelType::Light && map && m_selection.id < map->light_count) {
        m_detailsStack->setCurrentIndex(2);
        populateLightInspector(m_selection.id);
    } else if (m_selection.type == EditorSelType::Npc && rmj_npc_get(nw, m_selection.id)) {
        m_detailsStack->setCurrentIndex(3);
        populateNpcInspector(m_selection.id);
    } else if (m_selection.type == EditorSelType::Terrain && map && map->terrain_vert_count > 0) {
        m_detailsStack->setCurrentIndex(4);
        m_terrainInfoLabel->setText(
            QString("Terrain Grid %1 x %2 (%3 vertices)")
                .arg(map->terrain.grid_x).arg(map->terrain.grid_z).arg(map->terrain_vert_count)
        );
    } else {
        m_detailsStack->setCurrentIndex(0);
    }
}

void MainWindow::populateEntityInspector(u32 entityId) {
    rmj_map* map = rmj_engine_get_map(m_engine);
    int idx = findEntityIndexById(map, entityId);
    if (idx < 0) return;

    m_hasScrubSnap = false;
    ScopedUiLock uiLock(m_uiUpdateDepth);
    const rmj_map_entity& ent = map->entities[idx];
    QString actorNm = ent.name[0] ? QString::fromUtf8(ent.name) : QString("Actor_%1").arg(ent.id);
    m_entNameEdit->setText(actorNm);

    const rmj_mesh_asset* cm = (ent.custom_mesh_id > 0U) ? rmj_map_find_mesh(map, ent.custom_mesh_id) : nullptr;
    if (ent.custom_mesh_id > 0U) {
        m_entMetaLabel->setText(QString("CustomMesh (%1)  |  ID #%2")
                                    .arg(cm && cm->name[0] ? cm->name : "Imported")
                                    .arg(ent.id));
        if (m_entMeshAssetLabel) {
            m_entMeshAssetLabel->setText(cm
                ? QString("%1 (%2 verts, %3 tris)").arg(cm->name).arg(cm->vertex_count).arg(cm->index_count / 3U)
                : QString("Missing Custom Mesh #%1").arg(ent.custom_mesh_id));
        }
        if (m_entGenLodBtn) m_entGenLodBtn->setEnabled(cm != nullptr);
    } else {
        m_entMetaLabel->setText(QString("%1  |  ID #%2").arg(meshKindLabel(ent.mesh_kind)).arg(ent.id));
        if (m_entMeshAssetLabel) m_entMeshAssetLabel->setText(meshKindLabel(ent.mesh_kind));
        if (m_entGenLodBtn) m_entGenLodBtn->setEnabled(false);
    }

    if (m_entMeshAssetCombo) {
        const QSignalBlocker bMesh(m_entMeshAssetCombo);
        m_entMeshAssetCombo->clear();
        m_entMeshAssetCombo->addItem("Cube (Primitive)", QString("builtin:%1").arg((int)RMJ_MESH_CUBE));
        m_entMeshAssetCombo->addItem("Sphere (Primitive)", QString("builtin:%1").arg((int)RMJ_MESH_SPHERE));
        m_entMeshAssetCombo->addItem("Capsule (Primitive)", QString("builtin:%1").arg((int)RMJ_MESH_CAPSULE));
        m_entMeshAssetCombo->addItem("Plane (Primitive)", QString("builtin:%1").arg((int)RMJ_MESH_PLANE));
        m_entMeshAssetCombo->addItem("Biped Rig (Skinned)", QString("builtin:%1").arg((int)RMJ_MESH_BIPED_SKINNED));
        for (u32 i = 0; i < map->custom_mesh_count; ++i) {
            const rmj_mesh_asset& mc = map->custom_meshes[i];
            QString mn = mc.name[0] ? QString::fromUtf8(mc.name) : QString("Mesh_%1").arg(mc.id);
            m_entMeshAssetCombo->addItem(
                QString("Custom #%1: %2 (%3 tris)").arg(mc.id).arg(mn).arg(mc.index_count / 3U),
                QString("custom:%1").arg(mc.id));
        }
        QString curTok = (ent.custom_mesh_id > 0U)
                             ? QString("custom:%1").arg(ent.custom_mesh_id)
                             : QString("builtin:%1").arg((int)ent.mesh_kind);
        int mi = m_entMeshAssetCombo->findData(curTok);
        if (mi >= 0) m_entMeshAssetCombo->setCurrentIndex(mi);
    }

    const auto isMeshSkinned = [](const rmj_mesh_asset* m) -> bool {
        return m && m->vertices && m->vertex_count > 0U &&
               (m->vertices[0].weights.x + m->vertices[0].weights.y + m->vertices[0].weights.z + m->vertices[0].weights.w) > 0.1f;
    };

    if (m_compTree) {
        m_compTree->clear();
        auto* rootComp = new QTreeWidgetItem(m_compTree, QStringList{
            QString("%1 (Self)").arg(actorNm),
            QString("Actor #%1").arg(ent.id)
        });
        rootComp->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Level, QColor(147, 197, 253)));
        auto* meshNode = new QTreeWidgetItem(rootComp, QStringList{
            (isMeshSkinned(cm) || ent.mesh_kind == RMJ_MESH_BIPED_SKINNED)
                ? QString("SkeletalMeshComponent") : QString("StaticMeshComponent"),
            cm ? QString::fromUtf8(cm->name) : meshKindLabel(ent.mesh_kind)
        });
        meshNode->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D, QColor(125, 211, 252)));
        auto* colNode = new QTreeWidgetItem(rootComp, QStringList{
            QString("CollisionComponent"),
            ent.has_physics ? (ent.is_static ? QString("Static RigidBody") : QString("Dynamic %1kg").arg(ent.mass, 0, 'f', 1)) : QString("Disabled")
        });
        colNode->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Bounds, QColor(74, 222, 128)));
        auto* matNode = new QTreeWidgetItem(rootComp, QStringList{
            QString("MaterialSlot"),
            QString("Slot %1").arg(ent.material_id)
        });
        matNode->setIcon(0, rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Shaders, QColor(251, 191, 36)));
        m_compTree->expandAll();
    }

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
    m_selHasPhysCheck->setChecked(ent.has_physics);
    m_selMassSpin->setValue(ent.mass > 0.0f ? ent.mass : 1.0f);
    if (m_selRestSpin) m_selRestSpin->setValue(ent.restitution);
    if (m_selFrictionSpin) m_selFrictionSpin->setValue(ent.friction);

    if ((int)ent.material_id < m_selMatCombo->count()) {
        const QSignalBlocker bMat(m_selMatCombo);
        m_selMatCombo->setCurrentIndex((int)ent.material_id);
    }
    populateMaterialInspector(ent.material_id);
}

void MainWindow::updateMaterialSwatchStyle(rmj_vec3 albedo) {
    int r = RMJ_CLAMP((int)(albedo.x * 255.0f + 0.5f), 0, 255);
    int g = RMJ_CLAMP((int)(albedo.y * 255.0f + 0.5f), 0, 255);
    int b = RMJ_CLAMP((int)(albedo.z * 255.0f + 0.5f), 0, 255);
    QColor c(r, g, b);
    QColor fg = (c.lightness() > 135) ? QColor(16, 18, 22) : QColor(245, 248, 252);
    m_matColorBtn->setText(QString("RGB(%1, %2, %3)").arg(r).arg(g).arg(b));
    m_matColorBtn->setStyleSheet(
        QString("background-color: %1; color: %2; font-weight: 700; border: 1px solid #495770;")
            .arg(c.name()).arg(fg.name())
    );
}

void MainWindow::populateMaterialInspector(u32 matId) {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || map->material_count == 0) return;
    u32 safeId = RMJ_MIN(matId, map->material_count - 1);
    const rmj_material& m = map->materials[safeId];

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
    if (m_matTransmissionSpin) m_matTransmissionSpin->setValue(m.transmission);
    if (m_matUvScaleX) m_matUvScaleX->setValue(m.uv_scale.x > 0.0f ? m.uv_scale.x : 1.0f);
    if (m_matUvScaleY) m_matUvScaleY->setValue(m.uv_scale.y > 0.0f ? m.uv_scale.y : 1.0f);

    const u32 texIds[5] = {
        m.albedo_tex_id, m.normal_tex_id, m.mr_tex_id, m.ao_tex_id, m.emissive_tex_id
    };
    rmj_tex_preset activePreset = RMJ_TEX_PRESET_NONE;
    for (int s = 0; s < 5; ++s) {
        if (!m_matTexBtns[s]) continue;
        const rmj_texture_asset* ta = rmj_map_find_texture(map, texIds[s]);
        if (ta) {
            if (ta->rgba8 && ta->width > 0 && ta->height > 0) {
                QImage thumb = QImage(ta->rgba8, (int)ta->width, (int)ta->height, QImage::Format_RGBA8888)
                                   .scaled(16, 16, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
                m_matTexBtns[s]->setIcon(QIcon(QPixmap::fromImage(thumb)));
            } else {
                m_matTexBtns[s]->setIcon(QIcon());
            }
            m_matTexBtns[s]->setText(QString("%1 (%2px)")
                .arg(ta->name[0] ? ta->name : "Tex").arg(ta->width));
            m_matTexBtns[s]->setToolTip(QString("%1 (%2x%3)").arg(ta->name[0] ? ta->name : "Tex").arg(ta->width).arg(ta->height));
            if (s == 0 && ta->preset != RMJ_TEX_PRESET_NONE) activePreset = ta->preset;
        } else {
            m_matTexBtns[s]->setIcon(QIcon());
            m_matTexBtns[s]->setText("None (Assign...)");
            m_matTexBtns[s]->setToolTip("Load or assign texture map");
        }
    }
    if (m_matPresetCombo) {
        const QSignalBlocker bp(m_matPresetCombo);
        int pi = m_matPresetCombo->findData((int)activePreset);
        if (pi >= 0) m_matPresetCombo->setCurrentIndex(pi);
    }
}

void MainWindow::updateLightSwatchStyle(rmj_vec3 color) {
    int r = RMJ_CLAMP((int)(color.x * 255.0f + 0.5f), 0, 255);
    int g = RMJ_CLAMP((int)(color.y * 255.0f + 0.5f), 0, 255);
    int b = RMJ_CLAMP((int)(color.z * 255.0f + 0.5f), 0, 255);
    QColor c(r, g, b);
    QColor fg = (c.lightness() > 135) ? QColor(16, 18, 22) : QColor(245, 248, 252);
    m_lightColorBtn->setText(QString("RGB(%1, %2, %3)").arg(r).arg(g).arg(b));
    m_lightColorBtn->setStyleSheet(
        QString("background-color: %1; color: %2; font-weight: 700; border: 1px solid #495770;")
            .arg(c.name()).arg(fg.name())
    );
}

void MainWindow::populateLightInspector(u32 lightIdx) {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || lightIdx >= map->light_count) return;
    ScopedUiLock uiLock(m_uiUpdateDepth);
    const rmj_pt_light& l = map->lights[lightIdx];
    m_lightTitleLabel->setText(QString("PointLight_%1").arg(lightIdx));
    m_lightPosX->setValue(l.pos.x);
    m_lightPosY->setValue(l.pos.y);
    m_lightPosZ->setValue(l.pos.z);
    updateLightSwatchStyle(l.color);
    m_lightIntensitySpin->setValue(l.intensity);
    m_lightRadiusSpin->setValue(l.radius);
    if (m_lightDisableShadowsCheck) m_lightDisableShadowsCheck->setChecked(l.disable_shadows);
}

void MainWindow::populateNpcInspector(u32 npcId) {
    const rmj_npc* npc = rmj_npc_get(rmj_engine_get_npcs(m_engine), npcId);
    if (!npc) return;
    ScopedUiLock uiLock(m_uiUpdateDepth);
    m_npcTitleLabel->setText(QString("%1 (#%2)").arg(npc->name).arg(npc->id));
    m_npcPosX->setValue(npc->pos.x);
    m_npcPosY->setValue(npc->pos.y);
    m_npcPosZ->setValue(npc->pos.z);
    m_npcYawSpin->setValue(npc->yaw_rad * (180.0 / RMJ_PI));
    m_npcLiveStatsLabel->setText(
        QString("Faction: %1 | %2\nHealth: %3 | Alert: %4\nGoal: %5")
            .arg(factionName(npc->faction))
            .arg(lodName(npc->lod))
            .arg(npc->alive ? QString::number((int)npc->health) : "RAGDOLL")
            .arg(npc->alertness, 0, 'f', 2)
            .arg(npc->alive ? goalName(npc->active_goal) : "DEAD")
    );
}

void MainWindow::onEntityTransformCommitted(u32 entityId, EntityTransformSnapshot before, EntityTransformSnapshot after) {
    m_undoStack->push(new CmdTransformEntity(
        m_engine, entityId, before, after,
        [this]() {
            populateInspectorForSelection();
            refreshOutliner();
        },
        "Viewport Gizmo Transform"
    ));
}

void MainWindow::onLightMovedCommitted(u32 lightIdx, rmj_pt_light before, rmj_pt_light after) {
    m_undoStack->push(new CmdEditLight(
        m_engine, lightIdx, before, after,
        [this]() {
            populateInspectorForSelection();
            refreshOutliner();
        }
    ));
}

void MainWindow::onNpcMovedCommitted(u32 npcId, rmj_vec3 beforePos, f32 beforeYaw, rmj_vec3 afterPos, f32 afterYaw) {
    m_undoStack->push(new CmdMoveNpc(
        m_engine, npcId, beforePos, beforeYaw, afterPos, afterYaw,
        [this]() {
            populateInspectorForSelection();
            refreshNpcTable();
        }
    ));
}

void MainWindow::onApplyEntityInspector() {
    if (m_uiUpdateDepth > 0 || m_selection.type != EditorSelType::Entity) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0) return;

    EntityTransformSnapshot before = (m_hasScrubSnap && m_scrubEntityId == m_selection.id)
                                         ? m_scrubBeforeSnap
                                         : snapshotFromEntity(map->entities[idx]);
    m_hasScrubSnap = false;
    EntityTransformSnapshot after = before;
    QString nm = m_entNameEdit->text().trimmed();
    if (!nm.isEmpty()) std::snprintf(after.name, sizeof(after.name), "%s", nm.toUtf8().constData());

    if (m_entMeshAssetCombo && m_entMeshAssetCombo->currentIndex() >= 0) {
        QString tok = m_entMeshAssetCombo->currentData().toString();
        if (tok.startsWith("custom:")) {
            u32 cmId = tok.mid(7).toUInt();
            const rmj_mesh_asset* cm = rmj_map_find_mesh(map, cmId);
            bool skinned = cm && cm->vertices && cm->vertex_count > 0U &&
                           (cm->vertices[0].weights.x + cm->vertices[0].weights.y + cm->vertices[0].weights.z + cm->vertices[0].weights.w) > 0.1f;
            after.custom_mesh_id = cmId;
            after.mesh_kind = skinned ? RMJ_MESH_BIPED_SKINNED : RMJ_MESH_CUBE;
        } else if (tok.startsWith("builtin:")) {
            after.custom_mesh_id = 0U;
            after.mesh_kind = (rmj_entity_mesh_kind)tok.mid(8).toInt();
        }
    }

    after.pos = rmj_v3((f32)m_selPosX->value(), (f32)m_selPosY->value(), (f32)m_selPosZ->value());
    after.rot = eulerDegToQuat(m_selRotYaw->value(), m_selRotPitch->value(), m_selRotRoll->value());
    after.scale = rmj_v3((f32)m_selScaleX->value(), (f32)m_selScaleY->value(), (f32)m_selScaleZ->value());
    after.is_static = m_selStaticCheck->isChecked();
    after.has_physics = m_selHasPhysCheck->isChecked();
    after.mass = (f32)m_selMassSpin->value();
    if (m_selRestSpin) after.restitution = (f32)m_selRestSpin->value();
    if (m_selFrictionSpin) after.friction = (f32)m_selFrictionSpin->value();
    if (m_selMatCombo->currentIndex() >= 0) {
        after.material_id = m_selMatCombo->currentData().toUInt();
    }

    m_undoStack->push(new CmdTransformEntity(
        m_engine, m_selection.id, before, after,
        [this]() {
            if (m_uiUpdateDepth == 0) populateInspectorForSelection();
            refreshOutliner();
        },
        "Edit Actor Details"
    ));
}

void MainWindow::onMakeMaterialUnique() {
    if (m_selection.type != EditorSelType::Entity) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0 || map->material_count == 0) return;

    rmj_map_entity& ent = map->entities[idx];
    u32 srcMat = RMJ_MIN(ent.material_id, map->material_count - 1);
    rmj_material copy = map->materials[srcMat];
    u32 newMatId = rmj_map_add_material(map, &copy);

    EntityTransformSnapshot before = snapshotFromEntity(ent);
    EntityTransformSnapshot after = before;
    after.material_id = newMatId;
    m_undoStack->push(new CmdTransformEntity(
        m_engine, ent.id, before, after,
        [this]() {
            refreshOutliner();
            populateInspectorForSelection();
        },
        "Assign Unique Material"
    ));
    logMessage(QString("Assigned unique PBR Material Slot %1 to '%2'.").arg(newMatId).arg(ent.name));
}

void MainWindow::onPickMaterialColor() {
    if (m_selection.type != EditorSelType::Entity) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0 || map->material_count == 0) return;

    u32 matId = RMJ_MIN(map->entities[idx].material_id, map->material_count - 1);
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
            refreshOutliner();
            populateInspectorForSelection();
        }
    ));
}

void MainWindow::onApplyMaterialEdits() {
    if (m_uiUpdateDepth > 0 || m_selection.type != EditorSelType::Entity) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0 || map->material_count == 0) return;

    u32 matId = RMJ_MIN(map->entities[idx].material_id, map->material_count - 1);
    const rmj_material before = map->materials[matId];
    rmj_material after = before;
    after.roughness    = (f32)m_matRoughSlider->value() / 100.0f;
    after.metallic     = (f32)m_matMetalSlider->value() / 100.0f;
    after.emission     = rmj_v3((f32)m_matEmitR->value(), (f32)m_matEmitG->value(), (f32)m_matEmitB->value());
    after.ior          = (f32)m_matIorSpin->value();
    after.transmission = m_matTransmissionSpin ? (f32)m_matTransmissionSpin->value() : before.transmission;
    if (m_matUvScaleX && m_matUvScaleY) {
        after.uv_scale = rmj_vec2{(f32)m_matUvScaleX->value(), (f32)m_matUvScaleY->value()};
    }

    m_matRoughLabel->setText(QString::number(after.roughness, 'f', 2));
    m_matMetalLabel->setText(QString::number(after.metallic, 'f', 2));

    m_undoStack->push(new CmdEditMaterial(
        m_engine, matId, before, after,
        [this]() {
            if (m_uiUpdateDepth == 0) populateInspectorForSelection();
            refreshOutliner();
        }
    ));
}

void MainWindow::onApplyPbrTexturePreset() {
    if (m_selection.type != EditorSelType::Entity || !m_matPresetCombo) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0 || map->material_count == 0) return;

    u32 matId = RMJ_MIN(map->entities[idx].material_id, map->material_count - 1);
    rmj_tex_preset preset = (rmj_tex_preset)m_matPresetCombo->currentData().toInt();
    const rmj_material before = map->materials[matId];
    if (!rmj_map_apply_pbr_preset(map, matId, preset, 128u)) return;
    const rmj_material after = map->materials[matId];
    map->materials[matId] = before; /* Apply via UndoStack cleanly */

    m_undoStack->push(new CmdEditMaterial(
        m_engine, matId, before, after,
        [this]() {
            populateInspectorForSelection();
            refreshOutliner();
            refreshContentBrowser();
        }
    ));
    logMessage(QString("Applied PBR texture preset '%1' to Material Slot %2.")
                   .arg(rmj_tex_preset_name(preset)).arg(matId));
}

void MainWindow::onPickTextureSlot(rmj_tex_channel_kind chan) {
    if (m_selection.type != EditorSelType::Entity) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0 || map->material_count == 0) return;

    QString path = QFileDialog::getOpenFileName(
        this, "Select Texture Image (PNG / TGA / BMP / PPM)", QString(),
        "Images (*.png *.tga *.bmp *.ppm *.pgm);;All Files (*)");
    if (path.isEmpty()) return;

    QFileInfo fi(path);
    u32 tid = rmj_map_add_texture_from_file(
        map, fi.baseName().toUtf8().constData(), path.toUtf8().constData(), chan);
    if (tid == 0U) {
        QMessageBox::warning(this, "Texture Load Failed",
                             "Could not decode the selected image file.");
        return;
    }

    u32 matId = RMJ_MIN(map->entities[idx].material_id, map->material_count - 1);
    const rmj_material before = map->materials[matId];
    rmj_material after = before;
    switch (chan) {
        case RMJ_TEX_CHAN_NORMAL:   after.normal_tex_id = tid; break;
        case RMJ_TEX_CHAN_MR:       after.mr_tex_id = tid; break;
        case RMJ_TEX_CHAN_AO:       after.ao_tex_id = tid; break;
        case RMJ_TEX_CHAN_EMISSIVE: after.emissive_tex_id = tid; break;
        case RMJ_TEX_CHAN_ALBEDO:
        default:                    after.albedo_tex_id = tid; break;
    }
    m_undoStack->push(new CmdEditMaterial(
        m_engine, matId, before, after,
        [this]() {
            populateInspectorForSelection();
            refreshOutliner();
            refreshContentBrowser();
        }
    ));
    logMessage(QString("Loaded texture '%1' into slot %2.").arg(fi.fileName()).arg((int)chan));
}

void MainWindow::onClearTextureSlot(rmj_tex_channel_kind chan) {
    if (m_selection.type != EditorSelType::Entity) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0 || map->material_count == 0) return;

    u32 matId = RMJ_MIN(map->entities[idx].material_id, map->material_count - 1);
    const rmj_material before = map->materials[matId];
    rmj_material after = before;
    switch (chan) {
        case RMJ_TEX_CHAN_NORMAL:   after.normal_tex_id = 0; break;
        case RMJ_TEX_CHAN_MR:       after.mr_tex_id = 0; break;
        case RMJ_TEX_CHAN_AO:       after.ao_tex_id = 0; break;
        case RMJ_TEX_CHAN_EMISSIVE: after.emissive_tex_id = 0; break;
        case RMJ_TEX_CHAN_ALBEDO:
        default:                    after.albedo_tex_id = 0; break;
    }
    m_undoStack->push(new CmdEditMaterial(
        m_engine, matId, before, after,
        [this]() {
            populateInspectorForSelection();
            refreshOutliner();
        }
    ));
}

void MainWindow::onPickLightColor() {
    if (m_selection.type != EditorSelType::Light) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || m_selection.id >= map->light_count) return;
    const rmj_pt_light before = map->lights[m_selection.id];
    QColor init(
        RMJ_CLAMP((int)(before.color.x * 255.0f), 0, 255),
        RMJ_CLAMP((int)(before.color.y * 255.0f), 0, 255),
        RMJ_CLAMP((int)(before.color.z * 255.0f), 0, 255)
    );
    QColor picked = QColorDialog::getColor(init, this, "Select Point Light Color");
    if (!picked.isValid()) return;

    rmj_pt_light after = before;
    after.color = rmj_v3((f32)picked.redF(), (f32)picked.greenF(), (f32)picked.blueF());
    m_undoStack->push(new CmdEditLight(m_engine, m_selection.id, before, after, [this]() {
        populateInspectorForSelection();
        refreshOutliner();
    }));
}

void MainWindow::onApplyLightEdits() {
    if (m_uiUpdateDepth > 0 || m_selection.type != EditorSelType::Light) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || m_selection.id >= map->light_count) return;
    const rmj_pt_light before = map->lights[m_selection.id];
    rmj_pt_light after = before;
    after.pos = rmj_v3((f32)m_lightPosX->value(), (f32)m_lightPosY->value(), (f32)m_lightPosZ->value());
    after.intensity = (f32)m_lightIntensitySpin->value();
    after.radius = (f32)m_lightRadiusSpin->value();
    if (m_lightDisableShadowsCheck) after.disable_shadows = m_lightDisableShadowsCheck->isChecked();
    m_undoStack->push(new CmdEditLight(m_engine, m_selection.id, before, after, [this]() {
        if (m_uiUpdateDepth == 0) populateInspectorForSelection();
        refreshOutliner();
    }));
}

void MainWindow::onApplyNpcEdits() {
    if (m_uiUpdateDepth > 0 || m_selection.type != EditorSelType::Npc) return;
    rmj_npc* npc = rmj_npc_get(rmj_engine_get_npcs(m_engine), m_selection.id);
    if (!npc) return;
    rmj_vec3 oldPos = npc->pos;
    f32 oldYaw = npc->yaw_rad;
    rmj_vec3 newPos = rmj_v3((f32)m_npcPosX->value(), (f32)m_npcPosY->value(), (f32)m_npcPosZ->value());
    f32 newYaw = (f32)(m_npcYawSpin->value() * (RMJ_PI / 180.0));
    m_undoStack->push(new CmdMoveNpc(m_engine, m_selection.id, oldPos, oldYaw, newPos, newYaw, [this]() {
        if (m_uiUpdateDepth == 0) populateInspectorForSelection();
        refreshNpcTable();
    }));
}

void MainWindow::onDeleteNpcDirect() {
    if (m_selection.type != EditorSelType::Npc) return;
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
    rmj_map* map = rmj_engine_get_map(m_engine);
    u32 targetId = m_selection.id;
    const rmj_npc* npc = rmj_npc_get(nw, targetId);
    QString nm = npc ? QString::fromUtf8(npc->name) : QString::number(targetId);

    /* Remove matching spawn descriptor by name so PIE reload doesn't resurrect a deleted NPC */
    if (map && npc) {
        for (u32 i = 0; i < map->npc_spawn_count; ++i) {
            if (std::strcmp(map->npc_spawns[i].name, npc->name) == 0) {
                rmj_map_remove_npc_spawn(map, i);
                break;
            }
        }
    }
    rmj_npc_remove(nw, targetId, phys);
    rmj_engine_mark_scene_dirty(m_engine);
    selectActor({});
    refreshNpcTable();
    logMessage(QString("Removed AI NPC '%1' from scene.").arg(nm));
}

void MainWindow::onPlacePresetActor(const QString& presetId) {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;

    /* Ensure at least one base material exists if starting from a cleared map */
    if (map->material_count == 0) {
        rmj_material defMat{};
        defMat.albedo = {0.65f, 0.68f, 0.72f};
        defMat.roughness = 0.55f;
        defMat.ior = 1.5f;
        rmj_map_add_material(map, &defMat);
    }

    rmj_vec3 cam{};
    f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
    rmj_vec3 fwd = rmj_v3_norm(rmj_v3(
        -std::sin(yaw) * std::cos(pitch),
        std::sin(pitch),
        -std::cos(yaw) * std::cos(pitch)
    ));
    rmj_vec3 pos = rmj_v3_add(cam, rmj_v3_scale(fwd, 4.5f));

    if (presetId == "light_warm" || presetId == "light_cool") {
        rmj_pt_light l{};
        l.pos = pos;
        l.radius = 0.65f;
        l.color = (presetId == "light_warm") ? rmj_v3(1.0f, 0.85f, 0.65f) : rmj_v3(0.55f, 0.78f, 1.0f);
        l.intensity = (presetId == "light_warm") ? 36.0f : 28.0f;
        m_undoStack->push(new CmdAddLight(m_engine, l, [this](EditorSelection sel) { selectActor(sel); }));
        logMessage(QString("Placed %1 at (%2, %3, %4)").arg(presetId).arg(pos.x,0,'f',1).arg(pos.y,0,'f',1).arg(pos.z,0,'f',1));
        return;
    }

    if (presetId.startsWith("npc_")) {
        rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        if (!nw) return;
        rmj_map_npc_spawn sp{};
        std::snprintf(sp.name, sizeof(sp.name), "%s_%u", presetId.toUtf8().constData(), rmj_npc_count(nw) + 1);
        if (presetId == "npc_guard") sp.faction = RMJ_FACTION_GUARD;
        else if (presetId == "npc_raider") sp.faction = RMJ_FACTION_RAIDER;
        else sp.faction = RMJ_FACTION_CIVILIAN;
        sp.pos = rmj_v3(pos.x, RMJ_MAX(0.9f, pos.y), pos.z);
        sp.patrol_a = sp.pos;
        sp.patrol_b = rmj_v3_add(sp.pos, rmj_v3(4.0f, 0.0f, 0.0f));
        rmj_map_add_npc_spawn(map, &sp);
        u32 id = rmj_npc_spawn(nw, &sp, phys);
        rmj_engine_mark_scene_dirty(m_engine);
        selectActor({EditorSelType::Npc, id});
        refreshNpcTable();
        logMessage(QString("Spawned NPC '%1' (#%2).").arg(sp.name).arg(id));
        return;
    }

    if (presetId == "car_sports" || presetId == "car_truck") {
        bool isTruck = (presetId == "car_truck");
        rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
        rmj_vehicle veh{};
        u32 wheelIds[4]{};
        f32 gy = rmj_map_sample_terrain_height(map, pos.x, pos.z);
        rmj_vec3 spawnP = rmj_v3(pos.x, RMJ_MAX(pos.y, gy + 1.0f), pos.z);
        u32 chId = rmj_map_spawn_vehicle_prefab(map, phys, spawnP, isTruck, &veh, wheelIds);
        if (chId != 0U) {
            if (m_viewport) m_viewport->setActiveVehicle(chId, wheelIds, veh);
            rmj_engine_mark_scene_dirty(m_engine);
            selectActor({EditorSelType::Entity, chId});
            refreshAllPanels();
            logMessage(QString("Spawned drivable %1 (#%2) with 4-wheel suspension.")
                           .arg(isTruck ? "Offroad 4x4 Truck" : "Sports Car").arg(chId));
        }
        return;
    }

    rmj_map_entity ent{};
    std::snprintf(ent.name, sizeof(ent.name), "%s_%u", presetId.toUtf8().constData(), nextUniqueEntityId(map));
    ent.pos = pos;
    ent.rot = rmj_quat_identity();
    ent.scale = rmj_v3(1.0f, 1.0f, 1.0f);
    ent.has_physics = true;
    ent.is_static = true;
    ent.mass = 3.0f;
    ent.restitution = 0.35f;
    ent.friction = 0.6f;
    ent.material_id = 0;

    if (presetId == "sphere") {
        ent.mesh_kind = RMJ_MESH_SPHERE;
    } else if (presetId == "capsule") {
        ent.mesh_kind = RMJ_MESH_CAPSULE;
    } else if (presetId == "biped") {
        ent.mesh_kind = RMJ_MESH_BIPED_SKINNED;
    } else if (presetId == "plane") {
        ent.mesh_kind = RMJ_MESH_PLANE;
        ent.pos.y = 0.0f;
        ent.scale = rmj_v3(12.0f, 1.0f, 12.0f);
    } else if (presetId == "beacon") {
        ent.mesh_kind = RMJ_MESH_CUBE;
        ent.scale = rmj_v3(2.2f, 0.25f, 2.2f);
        ent.has_physics = false;
        rmj_material em{};
        em.albedo = {1.0f, 0.92f, 0.8f};
        em.roughness = 0.2f;
        em.emission = {5.5f, 4.8f, 3.6f};
        em.ior = 1.5f;
        ent.material_id = rmj_map_add_material(map, &em);
    } else if (presetId == "crate_dyn") {
        ent.mesh_kind = RMJ_MESH_CUBE;
        ent.is_static = false;
        ent.mass = 2.5f;
    } else if (presetId == "chrome_dyn") {
        ent.mesh_kind = RMJ_MESH_SPHERE;
        ent.is_static = false;
        ent.mass = 8.0f;
        ent.restitution = 0.7f;
        rmj_material ch{};
        ch.albedo = {0.93f, 0.95f, 0.97f};
        ch.roughness = 0.08f;
        ch.metallic = 0.96f;
        ch.ior = 2.4f;
        ent.material_id = rmj_map_add_material(map, &ch);
    } else if (presetId == "ramp" || presetId == "bridge" || presetId == "tower" ||
               presetId == "tree_pine" || presetId == "tree_oak" || presetId == "boulder") {
        rmj_mesh_asset pm{};
        bool built = false;
        rmj_material mat{};
        mat.ior = 1.5f;
        if (presetId == "ramp") {
            built = rmj_mesh_build_ramp(5.2f, 2.2f, 8.5f, &pm);
            mat.albedo = {0.88f, 0.42f, 0.14f}; mat.roughness = 0.48f; mat.metallic = 0.22f;
            std::snprintf(mat.name, sizeof(mat.name), "M_StuntRamp");
        } else if (presetId == "bridge") {
            built = rmj_mesh_build_bridge(4.8f, 16.0f, &pm);
            mat.albedo = {0.52f, 0.56f, 0.62f}; mat.roughness = 0.42f; mat.metallic = 0.68f;
            std::snprintf(mat.name, sizeof(mat.name), "M_TrussBridge");
        } else if (presetId == "tower") {
            built = rmj_mesh_build_tower(4.2f, 18.0f, 5u, &pm);
            mat.albedo = {0.66f, 0.70f, 0.76f}; mat.roughness = 0.35f; mat.metallic = 0.72f;
            std::snprintf(mat.name, sizeof(mat.name), "M_Watchtower");
        } else if (presetId == "tree_pine" || presetId == "tree_oak") {
            bool pine = (presetId == "tree_pine");
            built = rmj_mesh_build_tree(pine, pine ? 7.2f : 6.0f, &pm);
            mat.albedo = pine ? rmj_v3(0.14f, 0.36f, 0.18f) : rmj_v3(0.22f, 0.46f, 0.16f);
            mat.roughness = 0.85f; mat.metallic = 0.0f;
            std::snprintf(mat.name, sizeof(mat.name), pine ? "M_PineFoliage" : "M_OakFoliage");
        } else {
            built = rmj_mesh_build_boulder(1.8f, nextUniqueEntityId(map) * 73u + 19u, &pm);
            mat.albedo = {0.42f, 0.40f, 0.38f}; mat.roughness = 0.88f; mat.metallic = 0.02f;
            std::snprintf(mat.name, sizeof(mat.name), "M_RockBoulder");
        }
        if (built) {
            ent.mesh_kind = RMJ_MESH_CUBE;
            ent.custom_mesh_id = rmj_map_add_mesh(map, &pm);
            ent.material_id = rmj_map_add_material(map, &mat);
            rmj_mesh_asset_free(&pm);
            f32 gy = rmj_map_sample_terrain_height(map, pos.x, pos.z);
            ent.pos.y = RMJ_MAX(gy, 0.0f);
        }
    } else {
        ent.mesh_kind = RMJ_MESH_CUBE;
    }
    if (presetId != "plane" && presetId != "beacon" &&
        presetId != "ramp" && presetId != "bridge" && presetId != "tower" &&
        presetId != "tree_pine" && presetId != "tree_oak" && presetId != "boulder") {
        ent.pos.y = RMJ_MAX(ent.pos.y, rmj_map_sample_terrain_height(map, ent.pos.x, ent.pos.z) + 0.6f);
    }

    m_undoStack->push(new CmdAddEntity(m_engine, ent, [this](EditorSelection sel) {
        selectActor(sel);
    }, QString("Place %1").arg(presetId)));
    logMessage(QString("Placed '%1' at (%2, %3, %4).").arg(ent.name).arg(ent.pos.x,0,'f',1).arg(ent.pos.y,0,'f',1).arg(ent.pos.z,0,'f',1));
}

void MainWindow::onDuplicateSelected() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || m_selection.type != EditorSelType::Entity) return;
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0) return;

    rmj_map_entity dup = map->entities[idx];
    dup.id = nextUniqueEntityId(map);
    dup.physics_body_id = 0;
    std::snprintf(dup.name, sizeof(dup.name), "%.15s_copy_%u", map->entities[idx].name, dup.id % 10000U);
    dup.pos.x += 1.25f;

    m_undoStack->push(new CmdAddEntity(m_engine, dup, [this](EditorSelection sel) {
        selectActor(sel);
    }, "Duplicate Actor"));
    logMessage(QString("Duplicated actor -> '%1'.").arg(dup.name));
}

void MainWindow::onDeleteSelected() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || !m_selection.isValid()) return;

    if (m_selection.type == EditorSelType::Entity) {
        int idx = findEntityIndexById(map, m_selection.id);
        if (idx < 0) return;
        QString nm = QString::fromUtf8(map->entities[idx].name);
        m_undoStack->push(new CmdDeleteEntity(m_engine, m_selection.id, [this](EditorSelection nextSel) {
            selectActor(nextSel);
        }));
        logMessage(QString("Deleted '%1' (Ctrl+Z to Undo).").arg(nm));
    } else if (m_selection.type == EditorSelType::Light) {
        if (m_selection.id >= map->light_count) return;
        m_undoStack->push(new CmdDeleteLight(m_engine, m_selection.id, [this](EditorSelection nextSel) {
            selectActor(nextSel);
        }));
        logMessage("Deleted Point Light (Ctrl+Z to Undo).");
    } else if (m_selection.type == EditorSelType::Npc) {
        onDeleteNpcDirect();
    } else if (m_selection.type == EditorSelType::Terrain) {
        onClearTerrain();
    }
}

void MainWindow::onClearTerrain() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;
    rmj_map_clear_terrain(map);
    rmj_engine_mark_scene_dirty(m_engine);
    if (m_selection.type == EditorSelType::Terrain) m_selection = {};
    m_viewport->setSelection(m_selection);
    refreshAllPanels();
    logMessage("Removed heightfield terrain mesh from level.");
}

void MainWindow::onRebuildTerrain() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;
    rmj_map_init_terrain(map, 24, 24, 2.0f, rmj_v3(-23.0f, 0.0f, -23.0f));
    for (u32 z = 0; z < map->terrain.grid_z; ++z) {
        for (u32 x = 0; x < map->terrain.grid_x; ++x) {
            f32 wx = map->terrain.origin.x + (f32)x * map->terrain.cell_size;
            f32 wz = map->terrain.origin.z + (f32)z * map->terrain.cell_size;
            f32 r = std::sqrt(wx * wx + wz * wz);
            map->terrain.heights[z * map->terrain.grid_x + x] =
                (r > 9.0f) ? (0.45f * std::sin(wx * 0.25f) * std::cos(wz * 0.25f) * RMJ_MIN((r - 9.0f) * 0.15f, 1.0f)) : 0.0f;
        }
    }
    /* Reload terrain vertices cleanly via clone (IDs preserved) and select Terrain */
    rmj_map* rebuilt = rmj_map_clone(map);
    rmj_engine_reload_world(m_engine, rebuilt);
    selectActor({EditorSelType::Terrain, 0});
    refreshAllPanels();
    logMessage("Rebuilt 24x24 heightfield terrain.");
}

void MainWindow::resetTransientWorldState() {
    if (m_viewport) m_viewport->clearActiveVehicle();
    if (m_vfxManager) m_vfxManager->clear();
    if (m_vfxPanel) m_vfxPanel->refreshList();
    if (m_undoStack) m_undoStack->clear();
}

void MainWindow::onClearScene() {
    if (isPieActive()) togglePiePlay(false);
    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    if (!map) return;

    while (map->entity_count > 0) rmj_map_remove_entity(map, map->entity_count - 1, phys);
    while (map->light_count > 0) rmj_map_remove_light(map, map->light_count - 1);
    while (map->npc_spawn_count > 0) rmj_map_remove_npc_spawn(map, map->npc_spawn_count - 1);
    if (nw) rmj_npc_clear(nw, phys);
    rmj_map_clear_terrain(map);

    resetTransientWorldState();
    m_selection = {};
    m_viewport->setSelection(m_selection);
    rmj_engine_mark_scene_dirty(m_engine);
    refreshAllPanels();
    logMessage("Cleared ALL entities, lights, NPCs, VFX emitters, and terrain from scene.");
}

void MainWindow::onNewEmptyVoidMap() {
    if (isPieActive()) togglePiePlay(false);
    rmj_map* fresh = rmj_map_create("empty_level");
    rmj_material m0{}; m0.albedo = {0.65f, 0.68f, 0.72f}; m0.roughness = 0.65f; m0.ior = 1.5f;
    rmj_map_add_material(fresh, &m0);
    rmj_pt_light key{{3.0f, 7.0f, 5.0f}, 0.8f, {1.0f, 0.96f, 0.90f}, 42.0f, false};
    rmj_map_add_light(fresh, &key);

    resetTransientWorldState();
    m_selection = {};
    m_viewport->setSelection(m_selection);
    rmj_engine_reload_world(m_engine, fresh);
    rmj_engine_set_camera(m_engine, rmj_v3(0.0f, 3.0f, 8.0f), 0.0f, -0.24f);
    refreshAllPanels();
    logMessage("Created Blank Zero Project canvas (0 props, 0 NPCs, 1 key light).");
}

void MainWindow::onNewStudioFloorMap() {
    if (isPieActive()) togglePiePlay(false);
    rmj_map* fresh = rmj_map_create("studio_floor");
    rmj_material m0{}; m0.albedo = {0.32f, 0.34f, 0.38f}; m0.roughness = 0.78f; m0.ior = 1.5f;
    rmj_map_add_material(fresh, &m0);

    rmj_map_entity flr{};
    std::snprintf(flr.name, sizeof(flr.name), "StudioFloor");
    flr.mesh_kind = RMJ_MESH_PLANE;
    flr.material_id = 0;
    flr.pos = {0.0f, 0.0f, 0.0f};
    flr.rot = rmj_quat_identity();
    flr.scale = {36.0f, 1.0f, 36.0f};
    flr.has_physics = true;
    flr.is_static = true;
    rmj_map_add_entity(fresh, &flr);

    rmj_pt_light key{{2.0f, 7.0f, 3.0f}, 0.8f, {1.0f, 0.95f, 0.90f}, 45.0f, false};
    rmj_map_add_light(fresh, &key);

    resetTransientWorldState();
    rmj_engine_reload_world(m_engine, fresh);
    rmj_map* cur = rmj_engine_get_map(m_engine);
    selectActor(cur && cur->entity_count > 0 ? EditorSelection{EditorSelType::Entity, cur->entities[0].id} : EditorSelection{});
    refreshAllPanels();
    logMessage("Created Studio Floor Stage (deletable floor + 1 key light).");
}

void MainWindow::onResetDemo() {
    if (isPieActive()) togglePiePlay(false);
    resetTransientWorldState();
    rmj_engine_reload_world(m_engine, rmj_map_build_default_demo());
    rmj_map* cur = rmj_engine_get_map(m_engine);
    selectActor(cur && cur->entity_count > 1 ? EditorSelection{EditorSelType::Entity, cur->entities[1].id} : EditorSelection{});
    refreshAllPanels();
    logMessage("Reset demo showcase arena.");
}

void MainWindow::onBuildOpenWorld(const QString& name, u32 gridSize, f32 cellSize, u32 biome) {
    if (isPieActive()) togglePiePlay(false);
    resetTransientWorldState();

    rmj_map* worldMap = rmj_map_build_open_world(
        name.toUtf8().constData(),
        gridSize,
        cellSize,
        biome,
        0x52414D4Au + biome * 977u
    );
    if (!worldMap) return;

    rmj_engine_reload_world(m_engine, worldMap);
    rmj_map* cur = rmj_engine_get_map(m_engine);
    rmj_engine_set_camera(m_engine, rmj_v3(0.0f, 8.5f, 22.0f), 0.0f, -0.22f);

    if (m_viewport) {
        m_viewport->autoDetectActiveVehicle();
    }
    u32 firstSel = (cur && cur->entity_count > 0) ? cur->entities[0].id : 0U;
    if (cur) {
        for (u32 i = 0; i < cur->entity_count; ++i) {
            if (std::strncmp(cur->entities[i].name, "SportsCar", 9) == 0) {
                firstSel = cur->entities[i].id;
                break;
            }
        }
    }
    selectActor(firstSel != 0U ? EditorSelection{EditorSelType::Entity, firstSel} : EditorSelection{});
    if (m_worldBiomeCombo) {
        const QSignalBlocker bb(m_worldBiomeCombo);
        int bi = m_worldBiomeCombo->findData((uint)biome);
        if (bi >= 0) m_worldBiomeCombo->setCurrentIndex(bi);
    }
    refreshAllPanels();
    f32 extentM = (f32)gridSize * cellSize;
    logMessage(QString("Generated Procedural Open World '%1' (%2x%2 grid · %3m · %4 actors) + 4-wheel vehicles. Click 'Drive Car' to drive!")
                   .arg(name).arg(gridSize).arg(extentM, 0, 'f', 0).arg(cur ? cur->entity_count : 0U));
}

void MainWindow::onStreamSubLevel() {
    rmj_map* dst = rmj_engine_get_map(m_engine);
    rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
    if (!dst) return;

    QString path = QFileDialog::getOpenFileName(this, "Stream Sub-Level (.rmjmap additive)", QString(), "Ramanuj Map (*.rmjmap);;All Files (*)");
    if (path.isEmpty()) return;

    rmj_map* src = rmj_map_load(path.toUtf8().constData());
    if (!src) {
        QMessageBox::warning(this, "Stream Failed", "Could not load sub-level .rmjmap file.");
        return;
    }

    bool okX = false, okZ = false;
    double offX = QInputDialog::getDouble(this, "Sub-Level Streaming Offset", "World Offset X (meters):", 45.0, -500.0, 500.0, 1, &okX);
    if (!okX) { rmj_map_destroy(src); return; }
    double offZ = QInputDialog::getDouble(this, "Sub-Level Streaming Offset", "World Offset Z (meters):", 0.0, -500.0, 500.0, 1, &okZ);
    if (!okZ) { rmj_map_destroy(src); return; }

    u32 merged = rmj_map_merge_sublevel(dst, src, rmj_v3((f32)offX, 0.0f, (f32)offZ), phys);
    rmj_map_destroy(src);
    rmj_engine_mark_scene_dirty(m_engine);
    refreshAllPanels();
    logMessage(QString("Streamed Sub-Level '%1' at (%2m, %3m) -> merged %4 actors + lights/meshes.")
                   .arg(QFileInfo(path).fileName()).arg(offX, 0, 'f', 1).arg(offZ, 0, 'f', 1).arg(merged));
}

void MainWindow::onToggleDriveMode(bool checked) {
    if (!m_viewport) return;
    if (checked && !m_viewport->autoDetectActiveVehicle()) {
        onPlacePresetActor("car_sports");
    }
    m_viewport->setDriveMode(checked);
    if (m_driveBtn) {
        const QSignalBlocker bd(m_driveBtn);
        m_driveBtn->setChecked(m_viewport->isDriveMode());
        m_driveBtn->setText(m_viewport->isDriveMode() ? "Exit Car (Esc)" : "Drive Car");
    }
}

void MainWindow::onAtmosphereSettingsChanged() {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (map) {
        if (m_sunAzimuthSlider) map->sun_azimuth_deg = (f32)m_sunAzimuthSlider->value();
        if (m_fogSlider) map->fog_density = (f32)m_fogSlider->value() * 0.0005f;
        if (m_cloudSlider) map->cloud_coverage = (f32)m_cloudSlider->value() * 0.01f;
        if (m_autoDayCycleCheck) map->auto_day_cycle = m_autoDayCycleCheck->isChecked();
    }
    if (m_todSlider) onTimeOfDayChanged(m_todSlider->value());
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
    resetTransientWorldState();
    rmj_engine_reload_world(m_engine, m);
    rmj_map* cur = rmj_engine_get_map(m_engine);
    selectActor(cur && cur->entity_count > 0 ? EditorSelection{EditorSelType::Entity, cur->entities[0].id} : EditorSelection{});
    refreshAllPanels();
    logMessage(QString("Loaded map: %1").arg(path));
}

void MainWindow::onSaveMap() {
    bool savingSnapshot = isPieActive();
    if (savingSnapshot) {
        logMessage("PIE is active — saving the pre-PIE editor snapshot (runtime simulation changes excluded).");
    }
    QString path = QFileDialog::getSaveFileName(this, savingSnapshot ? "Save Pre-PIE Snapshot (.rmjmap)" : "Save Ramanuj Map", "level.rmjmap", "Ramanuj Map (*.rmjmap)");
    if (path.isEmpty()) return;
    rmj_map* m = savingSnapshot ? m_pieSnapshot : rmj_engine_get_map(m_engine);
    if (rmj_map_save(m, path.toUtf8().constData())) {
        logMessage(QString("Saved %1 to: %2").arg(savingSnapshot ? "pre-PIE snapshot" : "map").arg(path));
        refreshContentBrowser();
    } else {
        QMessageBox::warning(this, "Save Failed", "Could not write .rmjmap file.");
    }
}

u32 MainWindow::importMeshFile(const QString& path, bool spawnIntoScene) {
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map || path.isEmpty()) return 0U;
    u32 cmId = rmj_map_add_mesh_from_file(map, path.toUtf8().constData());
    if (cmId == 0U) {
        logMessage(QString("Failed to import mesh: %1").arg(path));
        return 0U;
    }
    const rmj_mesh_asset* cm = rmj_map_find_mesh(map, cmId);
    if (spawnIntoScene && cm) {
        rmj_vec3 cam{}; f32 yaw = 0.0f, pitch = 0.0f;
        rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
        rmj_vec3 fwd = {-std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
        rmj_map_entity ent{};
        std::snprintf(ent.name, sizeof(ent.name), "%.24s_%u", cm->name[0] ? cm->name : "Mesh", nextUniqueEntityId(map));
        ent.mesh_kind = RMJ_MESH_CUBE;
        ent.custom_mesh_id = cmId;
        ent.material_id = 0;
        ent.pos = rmj_v3_add(cam, rmj_v3_scale(fwd, 5.5f));
        ent.pos.y = RMJ_MAX(ent.pos.y, 1.0f);
        ent.rot = rmj_quat_identity();
        ent.scale = rmj_v3(1.0f, 1.0f, 1.0f);
        ent.has_physics = true;
        ent.is_static = true;
        ent.mass = 5.0f;
        ent.restitution = 0.35f;
        ent.friction = 0.6f;
        m_undoStack->push(new CmdAddEntity(m_engine, ent, [this](EditorSelection sel) {
            selectActor(sel);
        }, QString("Import %1").arg(QString::fromUtf8(cm->name))));
    } else {
        rmj_engine_mark_scene_dirty(m_engine);
    }
    refreshContentBrowser();
    if (cm) {
        logMessage(QString("Imported custom mesh '%1' (#%2, %3 verts, %4 tris).")
                       .arg(cm->name).arg(cmId).arg(cm->vertex_count).arg(cm->index_count / 3U));
    }
    return cmId;
}

void MainWindow::onImportCustomMesh() {
    openImportDialog(QString());
}

void MainWindow::openImportDialog(const QString& initialPath) {
    rmj_ui::AssetImportDialog dlg(initialPath, this);
    if (dlg.exec() != QDialog::Accepted || !dlg.hasValidMesh()) return;

    rmj_map* map = rmj_engine_get_map(m_engine);
    if (!map) return;

    const rmj_ui::MeshImportOptions opts = dlg.options();
    rmj_mesh_asset transformed{};
    rmj_ui::applyMeshTransformPipeline(dlg.rawMesh(), opts, &transformed);

    u32 cmId = rmj_map_add_mesh(map, &transformed);
    rmj_mesh_asset_free(&transformed);
    if (cmId == 0U) {
        QMessageBox::warning(this, "Mesh Import Failed",
                             "Failed to register transformed mesh in level asset bank.");
        return;
    }

    if (opts.lodChainMode >= 1) rmj_map_generate_mesh_lod(map, cmId, 0.50f);
    if (opts.lodChainMode >= 2) rmj_map_generate_mesh_lod(map, cmId, 0.25f);

    u32 assignMatId = 0;
    if (opts.materialPresetIdx > 0 && opts.materialPresetIdx <= (int)RMJ_ARRAY_COUNT(kMaterialPresets)) {
        const auto& mp = kMaterialPresets[opts.materialPresetIdx - 1];
        rmj_material newMat{};
        std::snprintf(newMat.name, sizeof(newMat.name), "%s", mp.name);
        newMat.albedo = mp.albedo;
        newMat.roughness = mp.roughness;
        newMat.metallic = mp.metallic;
        newMat.uv_scale = rmj_vec2{1.0f, 1.0f};
        newMat.emission = mp.emission;
        newMat.ior = mp.ior;
        assignMatId = rmj_map_add_material(map, &newMat);
    }

    const rmj_mesh_asset* cm = rmj_map_find_mesh(map, cmId);
    if (opts.spawnInScene && cm) {
        rmj_map_entity ent{};
        std::snprintf(ent.name, sizeof(ent.name), "%.24s_%u",
                      cm->name[0] ? cm->name : "Mesh", nextUniqueEntityId(map));
        ent.mesh_kind = RMJ_MESH_CUBE;
        ent.custom_mesh_id = cmId;
        ent.material_id = assignMatId;
        if (opts.spawnAtOrigin) {
            ent.pos = rmj_v3(0.0f, 0.0f, 0.0f);
        } else {
            rmj_vec3 cam{}; f32 yaw = 0.0f, pitch = 0.0f;
            rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
            rmj_vec3 fwd = {-std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
            ent.pos = rmj_v3_add(cam, rmj_v3_scale(fwd, 5.0f));
            ent.pos.y = RMJ_MAX(ent.pos.y, 0.0f);
        }
        ent.rot = rmj_quat_identity();
        ent.scale = rmj_v3(1.0f, 1.0f, 1.0f);
        ent.has_physics = opts.generateCollider;
        ent.is_static = opts.staticMobility;
        ent.mass = 5.0f;
        ent.restitution = 0.35f;
        ent.friction = 0.6f;

        m_undoStack->push(new CmdAddEntity(m_engine, ent, [this](EditorSelection sel) {
            selectActor(sel);
        }, QString("Import %1").arg(QString::fromUtf8(cm->name))));
    } else {
        rmj_engine_mark_scene_dirty(m_engine);
    }

    refreshContentBrowser();
    if (cm) {
        const char* lodStr = (opts.lodChainMode >= 2) ? ", +LOD1/LOD2" : ((opts.lodChainMode == 1) ? ", +50% LOD1" : "");
        logMessage(QString("Imported '%1' (#%2, %3 verts, %4 tris%5).")
                       .arg(cm->name).arg(cmId).arg(cm->vertex_count).arg(cm->index_count / 3U)
                       .arg(lodStr));
    }
}

void MainWindow::onViewportFileDropped(const QString& path) {
    if (path.isEmpty()) return;
    if (path.endsWith(".rmjmap", Qt::CaseInsensitive)) {
        if (isPieActive()) togglePiePlay(false);
        rmj_map* m = rmj_map_load(path.toUtf8().constData());
        if (m) {
            resetTransientWorldState();
            rmj_engine_reload_world(m_engine, m);
            rmj_map* cur = rmj_engine_get_map(m_engine);
            selectActor(cur && cur->entity_count > 0 ? EditorSelection{EditorSelType::Entity, cur->entities[0].id} : EditorSelection{});
            refreshAllPanels();
            logMessage(QString("Opened dropped level map: %1").arg(path));
        }
    } else {
        openImportDialog(path);
    }
}

void MainWindow::onContentAssetDropped(const QString& token, const QPoint& pos) {
    if (token.isEmpty()) return;
    if ((token.startsWith("mat:") || token.startsWith("matslot:") || token.startsWith("tex:")) && m_viewport) {
        EditorSelection picked = m_viewport->pickActorAtScreen(pos);
        if (picked.type == EditorSelType::Entity && picked.isValid()) {
            selectActor(picked);
        }
    }
    auto* dummy = new QListWidgetItem();
    dummy->setData(Qt::UserRole, token);
    onContentItemActivated(dummy);
    delete dummy;
}

void MainWindow::onOpenCommandPalette() {
    rmj_ui::CommandPaletteDialog pal(this);
    std::vector<rmj_ui::StudioCommandEntry> cmds;

    cmds.push_back({"Project", "Open Project & Template Hub", "Zero Project / Look-Dev / Showcase", "Ctrl+N",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Level, QColor(147, 197, 253)),
                    [this]() { onOpenProjectHub(); }});
    cmds.push_back({"Project", "New Blank Zero Project", "Pure 0-mesh empty canvas", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Grid),
                    [this]() { onNewEmptyVoidMap(); }});
    cmds.push_back({"Asset", "Import 3D Mesh (.obj / .glb / .gltf)", "Blender/glTF pipeline + LODs + Collider", "Ctrl+I",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Import, QColor(147, 197, 253)),
                    [this]() { onImportCustomMesh(); }});
    cmds.push_back({"Level", "Save Current Level (.rmjmap)", "Persist scene geometry, lights & NPCs", "Ctrl+S",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Save),
                    [this]() { onSaveMap(); }});
    cmds.push_back({"PIE", isPieActive() ? "Stop Play-In-Editor" : "Start Play-In-Editor (PIE)",
                    "Physics & AI simulation with rollback", "",
                    rmj_ui::makeStudioIcon(isPieActive() ? rmj_ui::StudioIcon::Stop : rmj_ui::StudioIcon::Play, QColor(74, 222, 128)),
                    [this]() { togglePiePlay(!isPieActive()); }});
    cmds.push_back({"Viewport", "Shading: Lit PBR", "Deferred/Clustered Vulkan GGX PBR", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D),
                    [this]() { m_viewport->setShadingMode(ViewportWidget::ShadingMode::Lit); }});
    cmds.push_back({"Viewport", "Shading: Wireframe Overlay", "Inspect scene polygon topology", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Grid),
                    [this]() { m_viewport->setShadingMode(ViewportWidget::ShadingMode::Wireframe); }});
    cmds.push_back({"Viewport", "Shading: Raytrace BVH", "Real-time SAH-BVH raytraced reflections & shadows", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Shaders, QColor(56, 189, 248)),
                    [this]() { m_viewport->setShadingMode(ViewportWidget::ShadingMode::Raytrace); }});
    cmds.push_back({"Viewport", "Shading: Path Trace GI", "Monte Carlo progressive Global Illumination", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Shaders, QColor(192, 132, 252)),
                    [this]() { m_viewport->setShadingMode(ViewportWidget::ShadingMode::PathTrace); }});
    cmds.push_back({"Viewport", "Shading: Geo Clay", "Sculptural clay shading inspection buffer", "4",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D),
                    [this]() { m_viewport->setShadingMode(ViewportWidget::ShadingMode::Clay); }});
    cmds.push_back({"Viewport", "Shading: Geo Normals", "World-space surface normal visualization", "5",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D),
                    [this]() { m_viewport->setShadingMode(ViewportWidget::ShadingMode::Normals); }});
    cmds.push_back({"Viewport", "Shading: Geo Slope", "Cliff steepness & angle-of-repose heatmap", "6",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D),
                    [this]() { m_viewport->setShadingMode(ViewportWidget::ShadingMode::Slope); }});
    cmds.push_back({"Viewport", "Shading: Geo Curvature", "Mean ridge/valley screen-space curvature", "7",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D),
                    [this]() { m_viewport->setShadingMode(ViewportWidget::ShadingMode::Curvature); }});
    cmds.push_back({"Viewport", "Focus Selected Actor", "Frame camera around current selection", "F",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Bounds),
                    [this]() { onFocusSelected(); }});
    cmds.push_back({"Viewport", "Reset Camera Perspective", "Return camera to default overview", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::CamReset),
                    [this]() { m_viewport->resetCamera(); }});
    cmds.push_back({"Spawn", "Spawn Static Cube", "Add cube actor in front of camera", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D),
                    [this]() { onPlacePresetActor("cube"); }});
    cmds.push_back({"Spawn", "Spawn Warm Point Light", "Add shadow-casting warm point light", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::LightBulb, QColor(253, 224, 71)),
                    [this]() { onPlacePresetActor("light_warm"); }});
    cmds.push_back({"Spawn", "Spawn Dynamic Physics Crate", "Drop rigid-body crate into scene", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D, QColor(52, 211, 153)),
                    [this]() { onDropCrate(); }});
    cmds.push_back({"Pipeline", "Hot-Reload GLSL Shaders", "Recompile & swap SPIR-V / GLSL shaders live", "Ctrl+R",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Shaders),
                    [this]() { onReloadShaders(); }});
    cmds.push_back({"Studio", "Open Static Mesh Editor (Modeling)", "Build parametric arches, stairs, cylinders & cones", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D, QColor(147, 197, 253)),
                    [this]() { focusWorkspaceTab(1); }});
    cmds.push_back({"Studio", "Open Material Graph Editor", "Node-based PBR Material Graph with live orb preview", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Shaders, QColor(56, 189, 248)),
                    [this]() { focusWorkspaceTab(2); }});
    cmds.push_back({"Studio", "Open Character Rig Creator", "Customize 7-bone procedural humanoid rigs & AI actors", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::NpcPawn, QColor(192, 132, 252)),
                    [this]() { focusWorkspaceTab(3); }});
    cmds.push_back({"Studio", "Open Particle FX Studio", "CPU additive particle emitter overlay (up to 4 shown in overview)", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Shaders, QColor(251, 146, 60)),
                    [this]() { focusWorkspaceTab(4); }});
    cmds.push_back({"Studio", "Open Code & Shaders IDE", "GLSL / C++ editor, shader hot-reload & make -j4 build", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Command, QColor(74, 222, 128)),
                    [this]() { focusWorkspaceTab(5); }});
    cmds.push_back({"Studio", "Open Physics & AI Simulation", "Constraints, Faction Matrix, gravity & impulses", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Play, QColor(56, 189, 248)),
                    [this]() { focusWorkspaceTab(6); }});
    cmds.push_back({"Window", "Toggle Content Drawer", "Show / hide bottom asset shelf", "Ctrl+Space",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Content),
                    [this]() { onToggleContentDrawer(); }});
    cmds.push_back({"Help", "Start Interactive Guided Tour", "7-step spotlight walkthrough", "",
                    rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Tour, QColor(147, 197, 253)),
                    [this]() { onStartTour(); }});

    rmj_map* map = rmj_engine_get_map(m_engine);
    if (map) {
        for (u32 i = 0; i < map->entity_count; ++i) {
            const rmj_map_entity& ent = map->entities[i];
            QString nm = ent.name[0] ? QString::fromUtf8(ent.name) : QString("Actor_%1").arg(ent.id);
            u32 eid = ent.id;
            cmds.push_back({"Select Actor", nm, "Focus & inspect entity", "",
                            rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Mesh3D, QColor(147, 197, 253)),
                            [this, eid]() {
                                selectActor({EditorSelType::Entity, eid});
                                onFocusSelected();
                            }});
        }
        for (u32 i = 0; i < map->light_count; ++i) {
            cmds.push_back({"Select Light", QString("PointLight_%1").arg(i), "Focus & inspect light", "",
                            rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::LightBulb, QColor(253, 224, 71)),
                            [this, i]() {
                                selectActor({EditorSelType::Light, i});
                                onFocusSelected();
                            }});
        }
    }

    pal.setCommands(std::move(cmds));
    pal.openPalette();
}

void MainWindow::onGenerateSelectedLod() {
    if (m_selection.type != EditorSelType::Entity) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0) return;

    const rmj_map_entity& ent = map->entities[idx];
    if (ent.custom_mesh_id == 0U) {
        logMessage("LOD generation applies to custom imported meshes (.obj/.glb).");
        return;
    }
    u32 lodId = rmj_map_generate_mesh_lod(map, ent.custom_mesh_id, 0.50f);
    if (lodId == 0U) {
        logMessage("Failed to generate 50% decimated LOD.");
        return;
    }
    EntityTransformSnapshot before = snapshotFromEntity(ent);
    EntityTransformSnapshot after = before;
    after.custom_mesh_id = lodId;
    const rmj_mesh_asset* lm = rmj_map_find_mesh(map, lodId);
    m_undoStack->push(new CmdTransformEntity(m_engine, ent.id, before, after, [this]() {
        populateInspectorForSelection();
        refreshOutliner();
        refreshContentBrowser();
    }, "Assign 50% Mesh LOD"));
    if (lm) {
        logMessage(QString("Generated & assigned LOD mesh '%1' (#%2: %3 tris).")
                       .arg(lm->name).arg(lodId).arg(lm->index_count / 3U));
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

void MainWindow::onRenderModeChanged(int idx) {
    ViewportWidget::ShadingMode sm = ViewportWidget::ShadingMode::Lit;
    if (idx == 1) sm = ViewportWidget::ShadingMode::Raytrace;
    else if (idx == 2) sm = ViewportWidget::ShadingMode::PathTrace;
    else if (idx == 3) sm = ViewportWidget::ShadingMode::Clay;
    else if (idx == 4) sm = ViewportWidget::ShadingMode::Normals;
    else if (idx == 5) sm = ViewportWidget::ShadingMode::Slope;
    else if (idx == 6) sm = ViewportWidget::ShadingMode::Curvature;
    m_viewport->setShadingMode(sm);
    logMessage(QString("Switched renderer to %1").arg(m_modeCombo->currentText()));
}

void MainWindow::onResScaleChanged(int idx) {
    m_viewport->setResolutionScale(m_scaleCombo->itemData(idx).toFloat());
}

void MainWindow::onPlayPauseToggled(bool checked) {
    rmj_engine_set_paused(m_engine, checked);
    m_playPauseBtn->setText(checked ? "Sim Paused" : "Sim Running");
    m_playPauseBtn->setIcon(rmj_ui::makeStudioIcon(checked ? rmj_ui::StudioIcon::Pause : rmj_ui::StudioIcon::Play));
    if (m_viewport) m_viewport->requestRedraw(2);
}

void MainWindow::onPieToggled(bool checked) {
    togglePiePlay(checked);
}

void MainWindow::togglePiePlay(bool play) {
    if (play && !m_pieSnapshot) {
        m_pieSnapshot = rmj_map_clone(rmj_engine_get_map(m_engine));
        rmj_engine_get_camera(m_engine, &m_pieSavedCamPos, &m_pieSavedCamYaw, &m_pieSavedCamPitch);

        rmj_engine_set_paused(m_engine, false);
        {
            const QSignalBlocker bp(m_playPauseBtn);
            m_playPauseBtn->setChecked(false);
            m_playPauseBtn->setText("Sim Running");
            m_playPauseBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Play));
        }
        {
            const QSignalBlocker bpie(m_pieBtn);
            m_pieBtn->setChecked(true);
            m_pieBtn->setText("Stop PIE");
            m_pieBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Stop, Qt::white));
        }
        m_viewport->setPieActive(true);
        statusBar()->showMessage("PIE RUNNING — Physics & Multi-Layer AI live! Click Stop PIE to roll back.");
        logMessage("Started Play-In-Editor (PIE) session (full world snapshot stored).");
    } else if (!play && m_pieSnapshot) {
        rmj_engine_set_paused(m_engine, true);
        resetTransientWorldState();
        rmj_engine_reload_world(m_engine, m_pieSnapshot);
        m_pieSnapshot = nullptr;
        rmj_engine_set_camera(m_engine, m_pieSavedCamPos, m_pieSavedCamYaw, m_pieSavedCamPitch);
        if (m_viewport) m_viewport->autoDetectActiveVehicle();

        {
            const QSignalBlocker bp(m_playPauseBtn);
            m_playPauseBtn->setChecked(true);
            m_playPauseBtn->setText("Sim Paused");
            m_playPauseBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Pause));
        }
        {
            const QSignalBlocker bpie(m_pieBtn);
            m_pieBtn->setChecked(false);
            m_pieBtn->setText("Play PIE");
            m_pieBtn->setIcon(rmj_ui::makeStudioIcon(rmj_ui::StudioIcon::Play, Qt::white));
        }
        m_viewport->setPieActive(false);
        refreshAllPanels();
        statusBar()->showMessage("Stopped PIE — World cleanly rolled back to pre-play snapshot.");
        logMessage("Stopped PIE — world rolled back cleanly.");
    }
}

void MainWindow::onStepFrame() {
    if (!isPieActive()) {
        togglePiePlay(true);
        rmj_engine_set_paused(m_engine, true);
        if (m_playPauseBtn) {
            const QSignalBlocker bp(m_playPauseBtn);
            m_playPauseBtn->setChecked(true);
            m_playPauseBtn->setText("Sim Paused");
        }
        logMessage("Auto-started PIE snapshot before single-step simulation.");
    }
    rmj_engine_step_sim_only(m_engine, 1.0f / 60.0f);
    refreshNpcTable();
    refreshPhysicsStats();
    populateInspectorForSelection();
    if (m_viewport) m_viewport->requestRedraw(2);
}

void MainWindow::onSnapSelectedToFloor() {
    if (m_selection.type != EditorSelType::Entity) return;
    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_physics_world* phys = rmj_engine_get_physics(m_engine);
    int idx = findEntityIndexById(map, m_selection.id);
    if (idx < 0 || !phys) return;

    const rmj_map_entity& ent = map->entities[idx];
    rmj_vec3 orig{ent.pos.x, ent.pos.y + 0.05f, ent.pos.z};
    rmj_ray ray{orig, rmj_v3(0.0f, -1.0f, 0.0f), 0.05f, 200.0f};
    rmj_physics_hit hit = rmj_physics_raycast(phys, ray, 0xFFFFFFFFu, ent.physics_body_id);
    f32 targetY = hit.hit ? hit.point.y : rmj_map_sample_terrain_height(map, ent.pos.x, ent.pos.z);

    /* Offset up by bottom half-height from local mesh bounds */
    f32 bottomH = 0.5f * ent.scale.y;
    if (ent.custom_mesh_id > 0U) {
        const rmj_mesh_asset* cm = rmj_map_find_mesh(map, ent.custom_mesh_id);
        if (cm) bottomH = RMJ_MAX(0.0f, -cm->bounds.min.y * ent.scale.y);
    } else if (ent.mesh_kind == RMJ_MESH_PLANE) {
        bottomH = 0.01f;
    } else if (ent.mesh_kind == RMJ_MESH_CAPSULE || ent.mesh_kind == RMJ_MESH_BIPED_SKINNED) {
        bottomH = 0.9f * ent.scale.y;
    }

    EntityTransformSnapshot before = snapshotFromEntity(ent);
    EntityTransformSnapshot after = before;
    after.pos.y = targetY + bottomH;
    m_undoStack->push(new CmdTransformEntity(m_engine, ent.id, before, after, [this]() {
        populateInspectorForSelection();
        refreshOutliner();
    }, "Snap Actor to Surface (End)"));
    logMessage(QString("Snapped '%1' to Y = %2m.").arg(ent.name).arg(after.pos.y, 0, 'f', 2));
}

void MainWindow::onExecuteConsoleCommand() {
    if (!m_consoleCmdEdit) return;
    QString cmd = m_consoleCmdEdit->text().trimmed();
    m_consoleCmdEdit->clear();
    if (cmd.isEmpty()) return;

    QString lc = cmd.toLower();
    logMessage(QString("> %1").arg(cmd));
    if (lc == "help") {
        logMessage("Console Commands: r.pbr | r.legacy | r.reload | stat | raycast | clear | gravity <val> | pie");
    } else if (lc == "r.pbr") {
        rmj_rhi_set_legacy_override(rmj_engine_get_rhi(m_engine), false);
        rmj_engine_mark_scene_dirty(m_engine);
        logMessage("[RHI] Clustered PBR + CSM pipeline active.");
    } else if (lc == "r.legacy") {
        rmj_rhi_set_legacy_override(rmj_engine_get_rhi(m_engine), true);
        logMessage("[RHI] Legacy raster.frag pipeline active.");
    } else if (lc == "r.reload") {
        onReloadShaders();
    } else if (lc == "stat") {
        focusWorkspaceTab(0);
        if (m_bottomTabs && m_bottomTabs->count() >= 3) m_bottomTabs->setCurrentIndex(2);
    } else if (lc == "raycast") {
        onCameraRaycast();
    } else if (lc == "pie") {
        togglePiePlay(!isPieActive());
    } else if (lc.startsWith("gravity ")) {
        bool ok = false;
        float g = lc.mid(8).trimmed().toFloat(&ok);
        if (ok && m_gravSlider) m_gravSlider->setValue((int)std::round(g * 10.0f));
    } else {
        logMessage(QString("Unknown command '%1' (type 'help').").arg(cmd));
    }
    if (m_viewport) m_viewport->requestRedraw(2);
}

void MainWindow::onReloadShaders() {
    bool ok = rmj_engine_reload_shaders(m_engine);
    logMessage(ok ? "Hot-reloaded GLSL shaders cleanly." : "Shader hot-reload failed.");
    if (m_viewport) m_viewport->requestRedraw(2);
}

void MainWindow::onBudgetChanged(double ms) {
    rmj_engine_set_frame_budget_ms(m_engine, ms);
}

void MainWindow::onTimeOfDayChanged(int value) {
    if (m_todSlider && m_todSlider->value() != value) {
        const QSignalBlocker b(m_todSlider);
        m_todSlider->setValue(value);
    }
    f32 hour = (f32)value / 10.0f;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (map) {
        map->time_of_day_hours = hour;
    }

    int hh = (int)hour;
    int mm = (int)std::round((hour - (f32)hh) * 60.0f);
    if (mm >= 60) { mm = 0; hh = (hh + 1) % 24; }
    m_todLabel->setText(QString("%1:%2").arg(hh, 2, 10, QChar('0')).arg(mm, 2, 10, QChar('0')));

    f32 azDeg = m_sunAzimuthSlider ? (f32)m_sunAzimuthSlider->value() : (map ? map->sun_azimuth_deg : 25.0f);
    f32 azRad = azDeg * (RMJ_PI / 180.0f);
    f32 sunAngle = ((hour - 6.0f) / 12.0f) * RMJ_PI;
    f32 elev = std::sin(sunAngle);
    f32 elevAbs = RMJ_MAX(0.08f, std::fabs(elev));
    rmj_vec3 visualDir = rmj_v3_norm(rmj_v3(
        std::cos(sunAngle) * std::cos(azRad),
        elev,
        std::cos(sunAngle) * std::sin(azRad)
    ));
    rmj_vec3 dir = rmj_v3_norm(rmj_v3(visualDir.x, elevAbs, visualDir.z));
    f32 warmth = RMJ_CLAMP(1.0f - (elevAbs * 0.7f), 0.0f, 1.0f);
    rmj_vec3 col = (elev > 0.0f)
        ? rmj_v3(1.0f, 0.96f - 0.24f * warmth, 0.92f - 0.44f * warmth)
        : rmj_v3(0.45f, 0.56f, 0.85f);
    f32 baseInt = m_sunIntSlider ? ((f32)m_sunIntSlider->value() / 10.0f) : 3.2f;
    f32 effInt = (elev > 0.0f) ? baseInt * (0.35f + 0.65f * elevAbs) : baseInt * 0.16f;
    if (map) {
        map->sun_intensity = effInt;
    }

    f32 fog = m_fogSlider ? ((f32)m_fogSlider->value() * 0.0005f) : (map ? map->fog_density : 0.012f);
    f32 cloud = m_cloudSlider ? ((f32)m_cloudSlider->value() * 0.01f) : (map ? map->cloud_coverage : 0.45f);

    rmj_rhi* rhi = rmj_engine_get_rhi(m_engine);
    if (rhi) {
        rmj_rhi_set_sun(rhi, dir, col, effInt);
        rmj_rhi_set_sky_params(rhi, visualDir, fog, cloud, (f32)m_uiRefreshCounter * 0.016f + hour * 20.0f);
        refreshLightingAndHdrStats();
        if (m_viewport) m_viewport->requestRedraw(2);
    }
}

void MainWindow::onSunIntensityChanged(int value) {
    if (m_sunIntSlider && m_sunIntSlider->value() != value) {
        const QSignalBlocker b(m_sunIntSlider);
        m_sunIntSlider->setValue(value);
    }
    f32 raw = (f32)value / 10.0f;
    m_sunIntLabel->setText(QString::number((double)raw, 'f', 1));
    onTimeOfDayChanged(m_todSlider->value());
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (map) {
        f32 hour = map->time_of_day_hours;
        f32 elev = std::sin(((hour - 6.0f) / 12.0f) * RMJ_PI);
        f32 elevAbs = RMJ_MAX(0.08f, std::fabs(elev));
        f32 effInt = (elev > 0.0f) ? raw * (0.35f + 0.65f * elevAbs) : raw * 0.15f;
        map->sun_intensity = effInt;
    }
}

void MainWindow::onTonemapChanged(int idx) {
    rmj_rhi* rhi = rmj_engine_get_rhi(m_engine);
    if (!rhi) return;
    rmj_tonemap_op op = (rmj_tonemap_op)m_tonemapCombo->itemData(idx).toInt();
    f32 exposure = (f32)m_exposureSlider->value() / 100.0f;
    rmj_rhi_set_tonemap(rhi, op, exposure);
    refreshLightingAndHdrStats();
    if (m_viewport) m_viewport->requestRedraw(2);
}

void MainWindow::onExposureChanged(int value) {
    f32 exposure = (f32)value / 100.0f;
    m_exposureLabel->setText(QString("%1 EV").arg(exposure, 0, 'f', 2));
    rmj_rhi* rhi = rmj_engine_get_rhi(m_engine);
    if (rhi) {
        rmj_tonemap_op op = (rmj_tonemap_op)m_tonemapCombo->currentData().toInt();
        rmj_rhi_set_tonemap(rhi, op, exposure);
        refreshLightingAndHdrStats();
        if (m_viewport) m_viewport->requestRedraw(2);
    }
}

void MainWindow::onFocusSelected() {
    m_viewport->focusOnSelection();
}

void MainWindow::onDamageSelectedNpc() {
    int row = m_npcTable->currentRow();
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    if (!nw || row < 0 || (u32)row >= rmj_npc_count(nw)) return;
    const rmj_npc* npc = rmj_npc_at(nw, (u32)row);
    bool lethal = rmj_npc_apply_damage(nw, npc->id, RMJ_BONE_HEAD, 65.0f,
                                       rmj_v3(12.0f, 4.0f, 0.0f), rmj_engine_get_physics(m_engine));
    refreshNpcTable();
    logMessage(QString("Headshot 2.5x on '%1' -> %2").arg(npc->name).arg(lethal ? "RAGDOLL" : "WOUNDED"));
}

void MainWindow::onRagdollSelectedNpc() {
    int row = m_npcTable->currentRow();
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    if (!nw || row < 0 || (u32)row >= rmj_npc_count(nw)) return;
    const rmj_npc* npc = rmj_npc_at(nw, (u32)row);
    rmj_npc_enable_ragdoll(nw, npc->id, rmj_engine_get_physics(m_engine));
    refreshNpcTable();
    logMessage(QString("Enabled physics ragdoll on '%1'.").arg(npc->name));
}

void MainWindow::onBroadcastSound() {
    rmj_npc_world* nw = rmj_engine_get_npcs(m_engine);
    rmj_vec3 cam{};
    rmj_engine_get_camera(m_engine, &cam, nullptr, nullptr);
    rmj_npc_emit_sound_event(nw, cam, 22.0f, 9999, RMJ_FACTION_RAIDER);
    refreshNpcTable();
    logMessage(QString("Broadcast sound alert at (%1, %2, %3).").arg(cam.x,0,'f',1).arg(cam.y,0,'f',1).arg(cam.z,0,'f',1));
}

void MainWindow::onGravityChanged(int value) {
    f32 gy = (f32)value / 10.0f;
    rmj_physics_set_gravity(rmj_engine_get_physics(m_engine), rmj_v3(0.0f, gy, 0.0f));
    if (m_gravLabel) m_gravLabel->setText(QString("%1 m/s²").arg(gy, 0, 'f', 2));
    if (m_simPanel && m_simPanel->gravSlider() && m_simPanel->gravSlider()->value() != value) {
        const QSignalBlocker bs(m_simPanel->gravSlider());
        m_simPanel->gravSlider()->setValue(value);
        if (m_simPanel->gravLabel()) m_simPanel->gravLabel()->setText(QString("%1 m/s²").arg(gy, 0, 'f', 2));
    }
}

void MainWindow::onDebugDrawToggled(bool checked) {
    rmj_engine_set_debug_draw(m_engine, checked);
}

void MainWindow::onDropCrate() {
    onPlacePresetActor("crate_dyn");
}

void MainWindow::onLaunchSphere() {
    onPlacePresetActor("chrome_dyn");
    rmj_map* map = rmj_engine_get_map(m_engine);
    rmj_vec3 cam{}; f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
    rmj_vec3 fwd = rmj_v3_norm(rmj_v3(-std::sin(yaw)*std::cos(pitch), std::sin(pitch), -std::cos(yaw)*std::cos(pitch)));
    if (map && map->entity_count > 0) {
        rmj_rigid_body* rb = rmj_physics_get_body(rmj_engine_get_physics(m_engine), map->entities[map->entity_count - 1].physics_body_id);
        if (rb) rb->vel = rmj_v3_scale(fwd, 14.0f);
    }
}

void MainWindow::onCameraRaycast() {
    rmj_vec3 cam{};
    f32 yaw = 0.0f, pitch = 0.0f;
    rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
    rmj_vec3 fwd = rmj_v3_norm(rmj_v3(
        -std::sin(yaw) * std::cos(pitch),
        std::sin(pitch),
        -std::cos(yaw) * std::cos(pitch)
    ));
    rmj_ray ray{cam, fwd, 0.05f, 150.0f};
    rmj_physics_hit hit = rmj_physics_raycast(rmj_engine_get_physics(m_engine), ray, 0xFFFFFFFFu, 0);
    m_viewport->setLastRaycastResult(hit);
    if (m_rayResultLabel) {
        if (hit.hit) {
            m_rayResultLabel->setText(QString("Hit Body #%1 @ %2m (%3, %4, %5)")
                                          .arg(hit.body_id).arg(hit.distance, 0, 'f', 2)
                                          .arg(hit.point.x, 0, 'f', 1).arg(hit.point.y, 0, 'f', 1).arg(hit.point.z, 0, 'f', 1));
        } else {
            m_rayResultLabel->setText("Raycast: no hit");
        }
    }
}

void MainWindow::refreshNpcTable() {
    if (!m_npcTable) return;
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
    if (prevRow >= 0 && prevRow < m_npcTable->rowCount()) m_npcTable->selectRow(prevRow);
}

void MainWindow::refreshPhysicsStats() {
    if (!m_physStatsLabel) return;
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
            QString("%1² | [%2m, %3m, %4m, %5m]")
                .arg(csm->shadow_res)
                .arg(csm->split_depths[0], 0, 'f', 1)
                .arg(csm->split_depths[1], 0, 'f', 1)
                .arg(csm->split_depths[2], 0, 'f', 1)
                .arg(csm->split_depths[3], 0, 'f', 1)
        );
    }
    rmj_hdr_stats hdr = rmj_rhi_get_hdr_stats(rhi);
    if (m_hdrTelemetryLabel) {
        m_hdrTelemetryLabel->setText(
            QString("Avg %1 | Peak %2 | Ev %3")
                .arg(hdr.avg_luminance, 0, 'f', 3)
                .arg(hdr.max_luminance, 0, 'f', 2)
                .arg(hdr.exposure, 0, 'f', 2)
        );
    }
}

void MainWindow::refreshProfilerAndConsole() {
    rmj_engine_stats st = rmj_engine_get_stats(m_engine);
    double budget = st.profiler.budget_ms > 0.1 ? st.profiler.budget_ms : 16.67;
    int pct = (int)((st.profiler.frame_ms / budget) * 100.0);
    if (pct > 100) pct = 100;
    m_budgetBar->setValue(pct);
    m_budgetBar->setFormat(
        QString("%1 / %2 ms (%3%4)").arg(st.profiler.frame_ms, 0, 'f', 2).arg(budget, 0, 'f', 2)
            .arg(pct).arg(st.profiler.over_budget ? "% OVER" : "%")
    );
    QString barCol = st.profiler.over_budget ? "#ef4444" : (pct > 80 ? "#f59e0b" : "#2bb673");
    m_budgetBar->setStyleSheet(QString("QProgressBar::chunk { background-color: %1; }").arg(barCol));

    QString zones;
    for (u32 i = 0; i < st.profiler.zone_count && i < RMJ_PROF_MAX_ZONES; ++i) {
        if (!st.profiler.zones[i].name[0]) continue;
        if (!zones.isEmpty()) zones += "  |  ";
        zones += QString("%1 %2ms (avg %3, pk %4)")
                     .arg(QString::fromUtf8(st.profiler.zones[i].name))
                     .arg(st.profiler.zones[i].last_ms, 0, 'f', 2)
                     .arg(st.profiler.zones[i].avg_ms, 0, 'f', 2)
                     .arg(st.profiler.zones[i].peak_ms, 0, 'f', 2);
    }
    m_profZonesLabel->setWordWrap(true);
    m_profZonesLabel->setText("Zones: " + (zones.isEmpty() ? "idle" : zones));

    QString tagStr;
    for (u32 t = 0; t < RMJ_MEM_TAG_COUNT; ++t) {
        if (st.memory.by_tag[t].live_bytes == 0U) continue;
        if (!tagStr.isEmpty()) tagStr += " | ";
        tagStr += QString("%1 %2KB")
                      .arg(rmj_mem_tag_name((rmj_mem_tag)t))
                      .arg((double)st.memory.by_tag[t].live_bytes / 1024.0, 0, 'f', 0);
    }
    m_memoryStatsLabel->setWordWrap(true);
    m_memoryStatsLabel->setText(
        QString("Heap: %1 MB live (Peak %2 MB)  —  %3")
            .arg((double)st.memory.total_live_bytes / (1024.0 * 1024.0), 0, 'f', 2)
            .arg((double)st.memory.total_peak_bytes / (1024.0 * 1024.0), 0, 'f', 2)
            .arg(tagStr.isEmpty() ? "none" : tagStr)
    );
    m_gpuCapsLabel->setText(
        QString("GPU: %1 (VK %2.%3 | RT:%4 RayQuery:%5) | Cull: %6/%7 vis (Frust:%8 HiZ:%9)")
            .arg(QString::fromUtf8(st.gpu.device_name))
            .arg(st.gpu.api_version_major).arg(st.gpu.api_version_minor)
            .arg(st.gpu.supports_ray_tracing_pipeline ? "Y" : "N")
            .arg(st.gpu.supports_ray_query ? "Y" : "N")
            .arg(st.cull.visible_instances).arg(st.cull.total_instances)
            .arg(st.cull.frustum_culled).arg(st.cull.occlusion_culled)
    );
}

void MainWindow::onContentCategoryChanged(int row) {
    Q_UNUSED(row);
    refreshContentBrowser();
}

void MainWindow::refreshContentBrowser() {
    if (!m_contentItems || !m_contentCategories) return;
    int cat = m_contentCategories->currentRow();
    QString f = m_contentFilter ? m_contentFilter->text().trimmed().toLower() : QString();
    m_contentItems->clear();
    rmj_map* map = rmj_engine_get_map(m_engine);

    auto makeMatCardIcon = [map](rmj_vec3 albedo, f32 metallic, f32 roughness, rmj_vec3 emVec,
                               u32 texAlbedoId, f32 transmission) {
        QPixmap pm(44, 44);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing, true);

        QColor base(
            RMJ_CLAMP((int)(albedo.x * 255.0f), 0, 255),
            RMJ_CLAMP((int)(albedo.y * 255.0f), 0, 255),
            RMJ_CLAMP((int)(albedo.z * 255.0f), 0, 255)
        );
        QColor emCol(
            RMJ_CLAMP((int)(emVec.x * 45.0f), 0, 255),
            RMJ_CLAMP((int)(emVec.y * 45.0f), 0, 255),
            RMJ_CLAMP((int)(emVec.z * 45.0f), 0, 255)
        );
        bool hasGlow = (emVec.x + emVec.y + emVec.z) > 0.1f;

        p.setPen(QPen(hasGlow ? emCol.lighter(130) : QColor(42, 49, 62), 1.2));
        p.setBrush(QColor(15, 18, 24));
        p.drawRoundedRect(QRectF(1.0, 1.0, 42.0, 42.0), 6.0, 6.0);

        QRectF sphRect(8.0, 5.0, 28.0, 28.0);
        p.save();
        QPainterPath clipPath;
        clipPath.addEllipse(sphRect);
        p.setClipPath(clipPath);

        const rmj_texture_asset* ta = (map && texAlbedoId > 0U) ? rmj_map_find_texture(map, texAlbedoId) : nullptr;
        if (ta && ta->rgba8 && ta->width > 0 && ta->height > 0) {
            QImage img(ta->rgba8, (int)ta->width, (int)ta->height, QImage::Format_RGBA8888);
            p.drawImage(sphRect, img);
            QRadialGradient shade(17.0, 13.0, 18.0);
            shade.setColorAt(0.0, QColor(255, 255, 255, hasGlow ? 80 : 48));
            shade.setColorAt(0.55, QColor(0, 0, 0, 15));
            shade.setColorAt(1.0, QColor(6, 8, 12, 165));
            p.fillRect(sphRect, shade);
        } else if (transmission > 0.25f) {
            for (int cy = 0; cy < 6; ++cy) {
                for (int cx = 0; cx < 6; ++cx) {
                    p.fillRect(QRectF(8.0 + cx * 5.0, 5.0 + cy * 5.0, 5.0, 5.0),
                               ((cx + cy) & 1) ? QColor(36, 46, 62) : QColor(66, 84, 110));
                }
            }
            QRadialGradient glassGrad(16.0, 13.0, 16.0);
            glassGrad.setColorAt(0.0, QColor(230, 246, 255, 195));
            glassGrad.setColorAt(0.6, QColor(140, 195, 230, 70));
            glassGrad.setColorAt(1.0, QColor(180, 225, 255, 165));
            p.fillRect(sphRect, glassGrad);
        } else {
            QRadialGradient grad(16.0, 13.0, 16.5);
            int specBoost = (int)((1.0f - RMJ_CLAMP(roughness, 0.05f, 1.0f)) * (115.0f + metallic * 95.0f));
            QColor hi = base.lighter(120 + specBoost / 2);
            QColor lo = base.darker(200);
            grad.setColorAt(0.0, hi);
            grad.setColorAt(0.55, base);
            grad.setColorAt(1.0, lo);
            p.fillRect(sphRect, grad);
        }
        p.restore();

        p.setPen(QPen(QColor(255, 255, 255, 42), 1.0));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(sphRect);

        /* Bottom PBR Roughness (Amber) + Metallic (Cyan) micro-bars */
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(28, 33, 42));
        p.drawRoundedRect(QRectF(6.0, 36.5, 15.0, 2.5), 1.0, 1.0);
        p.drawRoundedRect(QRectF(23.0, 36.5, 15.0, 2.5), 1.0, 1.0);
        p.setBrush(QColor(245, 158, 11));
        p.drawRoundedRect(QRectF(6.0, 36.5, 15.0 * RMJ_CLAMP(roughness, 0.05f, 1.0f), 2.5), 1.0, 1.0);
        p.setBrush(QColor(56, 189, 248));
        p.drawRoundedRect(QRectF(23.0, 36.5, 15.0 * RMJ_CLAMP(metallic, 0.0f, 1.0f), 2.5), 1.0, 1.0);

        return QIcon(pm);
    };

    auto makeBadgeCardIcon = [](QColor bg, QColor fg, const QString& glyph) {
        QPixmap pm(44, 44);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.setPen(QPen(fg.darker(135), 1.2));
        p.setBrush(bg);
        p.drawRoundedRect(QRectF(1.5, 1.5, 41.0, 41.0), 6.0, 6.0);
        QFont gf = p.font();
        gf.setBold(true);
        gf.setPointSize(glyph.size() > 2 ? 9 : 12);
        p.setFont(gf);
        p.setPen(fg);
        p.drawText(QRectF(1.5, 1.5, 41.0, 41.0), Qt::AlignCenter, glyph);
        return QIcon(pm);
    };

    if (cat == 0) {
        if (map) {
            for (u32 i = 0; i < map->material_count; ++i) {
                const rmj_material& m = map->materials[i];
                QString mname = m.name[0] ? QString::fromUtf8(m.name) : QString("Mat_%1").arg(i);
                if (!f.isEmpty() && !mname.toLower().contains(f)) continue;
                auto* it = new QListWidgetItem(
                    makeMatCardIcon(m.albedo, m.metallic, m.roughness, m.emission, m.albedo_tex_id, m.transmission),
                    QString("%1\nS%2 · r%3").arg(mname).arg(i).arg(m.roughness, 0, 'f', 1));
                it->setToolTip(QString("%1 [Slot %2] rough=%3 metal=%4 (Drag onto Viewport or Double-Click)")
                                   .arg(mname).arg(i).arg(m.roughness, 0, 'f', 2).arg(m.metallic, 0, 'f', 2));
                it->setData(Qt::UserRole, QString("matslot:%1").arg(i));
                m_contentItems->addItem(it);
            }
        }
        for (int i = 0; i < (int)RMJ_ARRAY_COUNT(kMaterialPresets); ++i) {
            const auto& mp = kMaterialPresets[i];
            if (!f.isEmpty() && !QString::fromUtf8(mp.name).toLower().contains(f)) continue;
            auto* it = new QListWidgetItem(
                makeMatCardIcon(mp.albedo, mp.metallic, mp.roughness, mp.emission, 0U, 0.0f),
                QString("%1\nr%2 m%3").arg(mp.name).arg(mp.roughness, 0, 'f', 1).arg(mp.metallic, 0, 'f', 1));
            it->setToolTip(QString("Preset %1 (Drag onto Viewport or Double-Click)").arg(mp.name));
            it->setData(Qt::UserRole, QString("mat:%1").arg(i));
            m_contentItems->addItem(it);
        }
    } else if (cat == 1) {
        auto* impIt = new QListWidgetItem(
            makeBadgeCardIcon(QColor(22, 52, 42), QColor(74, 222, 128), "+OBJ"),
            "Import Mesh");
        impIt->setToolTip("Import external .obj / .glb / .gltf 3D mesh");
        impIt->setData(Qt::UserRole, QStringLiteral("import_mesh"));
        m_contentItems->addItem(impIt);

        if (map) {
            for (u32 i = 0; i < map->custom_mesh_count; ++i) {
                const rmj_mesh_asset& cm = map->custom_meshes[i];
                QString mname = cm.name[0] ? QString::fromUtf8(cm.name) : QString("Mesh_%1").arg(cm.id);
                if (!f.isEmpty() && !mname.toLower().contains(f)) continue;
                auto* it = new QListWidgetItem(
                    makeBadgeCardIcon(QColor(34, 48, 68), QColor(125, 211, 252), "3D"),
                    QString("%1\n%2 tris").arg(mname).arg(cm.index_count / 3U));
                it->setToolTip(QString("%1 (%2 verts, %3 tris)").arg(mname).arg(cm.vertex_count).arg(cm.index_count / 3U));
                it->setData(Qt::UserRole, QString("custom_mesh:%1").arg(cm.id));
                m_contentItems->addItem(it);
            }
        }
        for (const auto& pp : kPlacePresets) {
            if (!f.isEmpty() && !QString::fromUtf8(pp.label).toLower().contains(f)) continue;
            auto* it = new QListWidgetItem(
                makeBadgeCardIcon(QColor(28, 34, 46), QColor(147, 197, 253), "ACT"),
                QString::fromUtf8(pp.label));
            it->setToolTip(QString("%1 — %2").arg(pp.label).arg(pp.desc));
            it->setData(Qt::UserRole, QString("spawn:%1").arg(pp.id));
            m_contentItems->addItem(it);
        }
    } else if (cat == 2) {
        auto* impTex = new QListWidgetItem(
            makeBadgeCardIcon(QColor(22, 52, 42), QColor(74, 222, 128), "+TEX"),
            "Load Texture");
        impTex->setToolTip("Load PNG / TGA / BMP / PPM texture map");
        impTex->setData(Qt::UserRole, QStringLiteral("import_tex"));
        m_contentItems->addItem(impTex);

        if (map) {
            static const char* chNames[5] = {"Albedo", "Normal", "M/R", "AO", "Emit"};
            for (u32 i = 0; i < map->texture_count; ++i) {
                const rmj_texture_asset& ta = map->textures[i];
                QString tname = ta.name[0] ? QString::fromUtf8(ta.name) : QString("Tex_%1").arg(ta.id);
                if (!f.isEmpty() && !tname.toLower().contains(f)) continue;
                QIcon ic;
                if (ta.rgba8 && ta.width > 0 && ta.height > 0) {
                    QImage thumb = QImage(ta.rgba8, (int)ta.width, (int)ta.height, QImage::Format_RGBA8888)
                                       .scaled(44, 44, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
                    ic = QIcon(QPixmap::fromImage(thumb));
                } else {
                    ic = makeBadgeCardIcon(QColor(34, 38, 48), QColor(148, 163, 184), "IMG");
                }
                const char* cstr = ((u32)ta.channel < 5U) ? chNames[ta.channel] : "Tex";
                auto* it = new QListWidgetItem(ic, QString("%1\n%2 %3").arg(tname).arg(cstr).arg(ta.width));
                it->setToolTip(QString("%1 [%2 %3x%4]").arg(tname).arg(cstr).arg(ta.width).arg(ta.height));
                it->setData(Qt::UserRole, QString("tex:%1").arg(ta.id));
                m_contentItems->addItem(it);
            }
        }
    } else if (cat == 3) {
        QDir d(QDir::currentPath());
        QStringList maps = d.entryList({"*.rmjmap"}, QDir::Files);
        for (const QString& mf : maps) {
            if (!f.isEmpty() && !mf.toLower().contains(f)) continue;
            auto* it = new QListWidgetItem(
                makeBadgeCardIcon(QColor(48, 38, 22), QColor(251, 191, 36), "MAP"),
                mf);
            it->setData(Qt::UserRole, QString("map:%1").arg(d.filePath(mf)));
            m_contentItems->addItem(it);
        }
        if (m_contentItems->count() == 0) {
            auto* info = new QListWidgetItem(
                makeBadgeCardIcon(QColor(30, 32, 38), QColor(113, 113, 122), "---"),
                "No .rmjmap");
            m_contentItems->addItem(info);
        }
    } else {
        QDir sd("shaders");
        QStringList shs = sd.entryList({"*.vert", "*.frag", "*.glsl"}, QDir::Files);
        for (const QString& sf : shs) {
            if (!f.isEmpty() && !sf.toLower().contains(f)) continue;
            auto* it = new QListWidgetItem(
                makeBadgeCardIcon(QColor(42, 30, 56), QColor(192, 132, 252), "SHD"),
                sf);
            it->setToolTip("Double-click to hot-reload shaders");
            it->setData(Qt::UserRole, QStringLiteral("shader_reload"));
            m_contentItems->addItem(it);
        }
    }
}

void MainWindow::onContentItemActivated(QListWidgetItem* item) {
    if (!item || !item->data(Qt::UserRole).isValid()) return;
    QString tag = item->data(Qt::UserRole).toString();
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (tag.startsWith("matslot:")) {
        u32 slot = tag.mid(8).toUInt();
        if (map && slot < map->material_count && m_selection.type == EditorSelType::Entity) {
            int idx = findEntityIndexById(map, m_selection.id);
            if (idx >= 0) {
                EntityTransformSnapshot before = snapshotFromEntity(map->entities[idx]);
                EntityTransformSnapshot after = before;
                after.material_id = slot;
                m_undoStack->push(new CmdTransformEntity(m_engine, m_selection.id, before, after, [this]() {
                    refreshOutliner();
                    populateInspectorForSelection();
                }, QString("Assign Material Slot %1").arg(slot)));
            }
        }
    } else if (tag.startsWith("mat:")) {
        int pi = tag.mid(4).toInt();
        if (pi < 0 || pi >= (int)RMJ_ARRAY_COUNT(kMaterialPresets)) return;
        const auto& mp = kMaterialPresets[pi];
        if (!map) return;

        rmj_material newMat{};
        std::snprintf(newMat.name, sizeof(newMat.name), "%s", mp.name);
        newMat.albedo = mp.albedo;
        newMat.roughness = mp.roughness;
        newMat.metallic = mp.metallic;
        newMat.uv_scale = rmj_vec2{1.0f, 1.0f};
        newMat.emission = mp.emission;
        newMat.ior = mp.ior;
        u32 slot = rmj_map_add_material(map, &newMat);

        if (m_selection.type == EditorSelType::Entity) {
            int idx = findEntityIndexById(map, m_selection.id);
            if (idx >= 0) {
                EntityTransformSnapshot before = snapshotFromEntity(map->entities[idx]);
                EntityTransformSnapshot after = before;
                after.material_id = slot;
                m_undoStack->push(new CmdTransformEntity(m_engine, m_selection.id, before, after, [this]() {
                    refreshOutliner();
                    populateInspectorForSelection();
                }, QString("Apply %1").arg(mp.name)));
                logMessage(QString("Applied preset '%1' (Slot %2) to selected entity.").arg(mp.name).arg(slot));
                return;
            }
        }
        rmj_engine_mark_scene_dirty(m_engine);
        refreshOutliner();
        refreshContentBrowser();
        logMessage(QString("Added preset '%1' as Material Slot %2.").arg(mp.name).arg(slot));
    } else if (tag == "import_mesh") {
        onImportCustomMesh();
    } else if (tag.startsWith("custom_mesh:")) {
        u32 cmId = tag.mid(12).toUInt();
        if (map && rmj_map_find_mesh(map, cmId)) {
            rmj_vec3 cam{}; f32 yaw = 0.0f, pitch = 0.0f;
            rmj_engine_get_camera(m_engine, &cam, &yaw, &pitch);
            rmj_vec3 fwd = {-std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
            rmj_map_entity ent{};
            const rmj_mesh_asset* cm = rmj_map_find_mesh(map, cmId);
            std::snprintf(ent.name, sizeof(ent.name), "%.24s_%u", cm->name[0] ? cm->name : "Mesh", nextUniqueEntityId(map));
            ent.mesh_kind = RMJ_MESH_CUBE;
            ent.custom_mesh_id = cmId;
            ent.pos = rmj_v3_add(cam, rmj_v3_scale(fwd, 5.0f));
            ent.pos.y = RMJ_MAX(ent.pos.y, 1.0f);
            ent.rot = rmj_quat_identity();
            ent.scale = rmj_v3(1.0f, 1.0f, 1.0f);
            ent.has_physics = true;
            ent.is_static = true;
            ent.mass = 5.0f;
            m_undoStack->push(new CmdAddEntity(m_engine, ent, [this](EditorSelection sel) {
                selectActor(sel);
            }, QString("Spawn Custom Mesh")));
        }
    } else if (tag == "import_tex") {
        onPickTextureSlot(RMJ_TEX_CHAN_ALBEDO);
    } else if (tag.startsWith("tex:")) {
        u32 texId = tag.mid(4).toUInt();
        const rmj_texture_asset* ta = rmj_map_find_texture(map, texId);
        if (ta && map && m_selection.type == EditorSelType::Entity && map->material_count > 0) {
            int idx = findEntityIndexById(map, m_selection.id);
            if (idx >= 0) {
                u32 matId = RMJ_MIN(map->entities[idx].material_id, map->material_count - 1);
                rmj_material before = map->materials[matId];
                rmj_material after = before;
                if (ta->channel == RMJ_TEX_CHAN_NORMAL) after.normal_tex_id = texId;
                else if (ta->channel == RMJ_TEX_CHAN_MR) after.mr_tex_id = texId;
                else if (ta->channel == RMJ_TEX_CHAN_AO) after.ao_tex_id = texId;
                else if (ta->channel == RMJ_TEX_CHAN_EMISSIVE) after.emissive_tex_id = texId;
                else after.albedo_tex_id = texId;
                m_undoStack->push(new CmdEditMaterial(m_engine, matId, before, after, [this]() {
                    populateInspectorForSelection();
                    refreshOutliner();
                }));
            }
        }
    } else if (tag.startsWith("spawn:")) {
        onPlacePresetActor(tag.mid(6));
    } else if (tag.startsWith("map:")) {
        if (isPieActive()) togglePiePlay(false);
        rmj_map* m = rmj_map_load(tag.mid(4).toUtf8().constData());
        if (m) {
            resetTransientWorldState();
            rmj_engine_reload_world(m_engine, m);
            selectActor({});
            refreshAllPanels();
            logMessage(QString("Loaded map from Content Drawer: %1").arg(tag.mid(4)));
        }
    } else if (tag == "shader_reload") {
        onReloadShaders();
    }
}

void MainWindow::onFrameStepped() {
    m_uiRefreshCounter++;
    rmj_map* map = rmj_engine_get_map(m_engine);
    if (map && map->auto_day_cycle && (m_uiRefreshCounter % 4) == 0) {
        f32 nextHr = map->time_of_day_hours + 0.025f;
        if (nextHr >= 24.0f) nextHr -= 24.0f;
        map->time_of_day_hours = nextHr;
        onTimeOfDayChanged((int)std::round(nextHr * 10.0f));
    }
    rmj_rhi* rhi = rmj_engine_get_rhi(m_engine);
    rmj_render_mode mode = rmj_rhi_get_mode(rhi);
    rmj_geo_debug_mode gmode = rmj_rhi_get_geo_debug_mode(rhi);
    int comboIdx = (int)mode;
    if (mode == RMJ_RENDER_RASTER && gmode != RMJ_GEO_VIEW_LIT) {
        comboIdx = 2 + (int)gmode;
    }
    if (m_modeCombo && m_modeCombo->currentIndex() != comboIdx) {
        const QSignalBlocker bm(m_modeCombo);
        m_modeCombo->setCurrentIndex(comboIdx);
    }
    if (m_sbBackendLbl) {
        rmj_engine_stats st = rmj_engine_get_stats(m_engine);
        m_sbBackendLbl->setText(QString("%1 · %2 FPS")
                                    .arg(st.active_backend == RMJ_BACKEND_VULKAN ? "Vulkan RHI" : "OpenGL RHI")
                                    .arg(st.fps, 0, 'f', 1));
    }
    if ((m_uiRefreshCounter % 10) == 0) {
        refreshNpcTable();
        refreshPhysicsStats();
        refreshProfilerAndConsole();
        if (!rmj_engine_is_paused(m_engine) && m_selection.isValid()) {
            populateInspectorForSelection();
        }
    }
    if ((m_uiRefreshCounter % 30) == 0) {
        refreshLightingAndHdrStats();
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
            "<h3 style='margin:4px 0; color:#e4e4e7;'>Ramanuj Studio — Level Editor v0.3</h3>"
            "<p style='color:#9ca3af; margin:2px 0;'>Native Linux C11 Engine + Qt6 Studio IDE &nbsp;|&nbsp; Pure GNU Make &amp; GCC</p>"
            "<hr style='border:1px solid #2d2d2d;'/>"
            "<p style='color:#d4d4d8; margin:4px 0;'><b>GPU:</b> %1 (Vulkan %2.%3)<br/>"
            "<b>Pipeline:</b> HDR RGBA16F + ACES Filmic, 4-Cascade CSM PCF, Hi-Z + Frustum Culling, "
            "Clustered Forward GGX PBR, SAH-BVH / HW RT (%4 / %5)</p>"
            "<p style='color:#a1a1aa; margin:4px 0;'><b>Controls:</b> Left-Click Pick &nbsp;|&nbsp; Q/W/E/R Gizmos &nbsp;|&nbsp; "
            "Space Cycle &nbsp;|&nbsp; Ctrl+Space Content Drawer &nbsp;|&nbsp; F Focus &nbsp;|&nbsp; Del Delete &nbsp;|&nbsp; Ctrl+Z/Y Undo/Redo</p>"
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
