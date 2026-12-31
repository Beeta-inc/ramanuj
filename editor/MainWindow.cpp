#include "MainWindow.hpp"
#include "FacialRigPanel.hpp"
#include "SequencerPanel.hpp"
#include "ViewportWidget.hpp"

#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
#include <QTreeWidget>
#include <QVBoxLayout>

#include <unordered_map>

MainWindow::MainWindow(rmj_editor* ed, QWidget* parent)
    : QMainWindow(parent), m_ed(ed) {
    resize(1360, 820);
    buildUi();
    m_pieTimer = new QTimer(this);
    m_pieTimer->setInterval(16);
    connect(m_pieTimer, &QTimer::timeout, this, &MainWindow::onPieTick);
    refreshAll();
}

MainWindow::~MainWindow() {
    if (m_pieTimer) m_pieTimer->stop();
}

void MainWindow::buildUi() {
    setStyleSheet(
        "QMainWindow, QWidget { background-color: #1f222a; color: #dce3ee; }"
        "QDockWidget::title { background-color: #292d38; padding: 5px; font-weight: bold; }"
        "QToolBar { background-color: #262a34; border-bottom: 1px solid #383e4c; spacing: 4px; }"
        "QTreeWidget, QListWidget, QPlainTextEdit, QLineEdit, QDoubleSpinBox, QComboBox {"
        "  background-color: #181a20; border: 1px solid #3a4050; border-radius: 3px; padding: 2px; }"
        "QPushButton { background-color: #323949; border: 1px solid #454e63; padding: 4px 8px; border-radius: 3px; }"
        "QPushButton:hover { background-color: #3f485d; }"
    );

    auto* tb = addToolBar("Main");
    tb->setMovable(false);
    tb->addAction("New", this, &MainWindow::onNewProject);
    tb->addAction("Open", this, &MainWindow::onOpenProject);
    tb->addAction("Save", this, &MainWindow::onSaveProject);
    tb->addSeparator();
    tb->addAction("Import .glb", this, &MainWindow::onImportGlb);
    tb->addAction("+ Entity", this, &MainWindow::onAddEntity);
    tb->addAction("Delete", this, &MainWindow::onDeleteEntity);
    tb->addSeparator();
    tb->addAction("Undo", this, &MainWindow::onUndo);
    tb->addAction("Redo", this, &MainWindow::onRedo);
    tb->addSeparator();
    tb->addAction("Play PIE", this, &MainWindow::onPiePlay);
    tb->addAction("Pause", this, &MainWindow::onPiePause);
    tb->addAction("Step", this, &MainWindow::onPieStep);
    tb->addAction("Stop", this, &MainWindow::onPieStop);

    m_viewport = new ViewportWidget(m_ed, this);
    setCentralWidget(m_viewport);

    /* Left Dock: Scene Outliner */
    auto* outDock = new QDockWidget("Outliner", this);
    m_outliner = new QTreeWidget(outDock);
    m_outliner->setHeaderLabels({ "Entity", "UUID" });
    m_outliner->setColumnWidth(0, 160);
    connect(m_outliner, &QTreeWidget::itemSelectionChanged, this, &MainWindow::onOutlinerSelectionChanged);
    outDock->setWidget(m_outliner);
    addDockWidget(Qt::LeftDockWidgetArea, outDock);

    /* Right Dock: Reflected Inspector */
    auto* insDock = new QDockWidget("Inspector (Reflected)", this);
    auto* insScroll = new QScrollArea(insDock);
    insScroll->setWidgetResizable(true);
    m_inspectorRoot = new QWidget(insScroll);
    m_inspectorLayout = new QVBoxLayout(m_inspectorRoot);
    m_inspectorLayout->setAlignment(Qt::AlignTop);
    insScroll->setWidget(m_inspectorRoot);
    insDock->setWidget(insScroll);
    addDockWidget(Qt::RightDockWidgetArea, insDock);

    /* Bottom Dock: Content Browser, Sequencer, Facial Rig & Output Log */
    auto* botDock = new QDockWidget("Content Browser", this);
    auto* botW = new QWidget(botDock);
    auto* botL = new QVBoxLayout(botW);
    auto* assignBtn = new QPushButton("Assign Selected Mesh to Entity", botW);
    connect(assignBtn, &QPushButton::clicked, this, &MainWindow::onAssignSelectedAsset);
    m_assets = new QListWidget(botW);
    botL->addWidget(m_assets);
    botL->addWidget(assignBtn);
    botDock->setWidget(botW);
    addDockWidget(Qt::BottomDockWidgetArea, botDock);

    auto* seqDock = new QDockWidget("Sequencer", this);
    m_sequencer = new SequencerPanel(
        m_ed,
        [this]() { return m_selected; },
        [this](const QString& line) { appendLogLine(line); },
        seqDock);
    seqDock->setWidget(m_sequencer);
    addDockWidget(Qt::BottomDockWidgetArea, seqDock);
    connect(m_sequencer, &SequencerPanel::poseApplied, this, &MainWindow::refreshAll);
    connect(m_sequencer, &SequencerPanel::cameraPreviewUpdated,
            m_viewport, &ViewportWidget::setCameraOverride);

    auto* facDock = new QDockWidget("Facial Rig (FACS)", this);
    m_facial = new FacialRigPanel(
        [this](const QString& line) { appendLogLine(line); },
        facDock);
    facDock->setWidget(m_facial);
    addDockWidget(Qt::BottomDockWidgetArea, facDock);
    connect(m_sequencer, &SequencerPanel::facialEvaluated,
            m_facial, &FacialRigPanel::onSequencerFacial);
    connect(m_facial, &FacialRigPanel::keyAuRequested,
            m_sequencer, &SequencerPanel::addFacialKey);

    auto* logDock = new QDockWidget("Output Log", this);
    m_log = new QPlainTextEdit(logDock);
    m_log->setReadOnly(true);
    m_log->setMaximumBlockCount(500);
    logDock->setWidget(m_log);
    addDockWidget(Qt::BottomDockWidgetArea, logDock);

    tabifyDockWidget(botDock, seqDock);
    tabifyDockWidget(seqDock, facDock);
    tabifyDockWidget(facDock, logDock);
    seqDock->raise();
}

void MainWindow::appendLogLine(const QString& line) {
    if (m_log) m_log->appendPlainText(line);
}

void MainWindow::updateWindowTitle() {
    const rmj_project_desc* p = rmj_editor_project_desc(m_ed);
    const QString name = p ? QString::fromUtf8(p->project_name) : QStringLiteral("Untitled");
    const QString mode = rmj_editor_is_pie_active(m_ed) ? QStringLiteral(" [PIE]") : QString();
    setWindowTitle(QString("Ramanuj Editor — %1%2").arg(name, mode));
    statusBar()->showMessage(QString("Entities: %1 | Assets: %2 | Undo: %3 | Redo: %4")
                             .arg(rmj_editor_entity_count(m_ed))
                             .arg(rmj_editor_asset_count(m_ed))
                             .arg(rmj_editor_can_undo(m_ed) ? rmj_editor_undo_label(m_ed) : "-")
                             .arg(rmj_editor_can_redo(m_ed) ? rmj_editor_redo_label(m_ed) : "-"));
}

void MainWindow::refreshAll() {
    rebuildOutliner();
    rebuildContentBrowser();
    rebuildInspector();
    m_viewport->setSelectedEntity(m_selected);
    m_viewport->refreshScene();
    updateWindowTitle();
}

void MainWindow::renderViewportNow() {
    if (m_viewport) m_viewport->renderFrameNow();
}

void MainWindow::rebuildOutliner() {
    m_rebuilding = true;
    m_outliner->clear();
    std::unordered_map<rmj_entity_uuid, QTreeWidgetItem*> items;
    const rmj_u32 n = rmj_editor_entity_count(m_ed);
    for (rmj_u32 i = 0U; i < n; ++i) {
        const rmj_entity_uuid id = rmj_editor_entity_uuid_at(m_ed, i);
        auto* it = new QTreeWidgetItem();
        it->setText(0, QString::fromUtf8(rmj_editor_entity_name(m_ed, id)));
        it->setText(1, QString::number(id));
        it->setData(0, Qt::UserRole, QVariant::fromValue<qulonglong>(id));
        items[id] = it;
    }
    for (rmj_u32 i = 0U; i < n; ++i) {
        const rmj_entity_uuid id = rmj_editor_entity_uuid_at(m_ed, i);
        const rmj_entity_uuid pid = rmj_editor_entity_parent(m_ed, id);
        if (pid != 0ULL && items.count(pid)) {
            items[pid]->addChild(items[id]);
        } else {
            m_outliner->addTopLevelItem(items[id]);
        }
        if (id == m_selected) items[id]->setSelected(true);
    }
    m_outliner->expandAll();
    m_rebuilding = false;
}

void MainWindow::rebuildContentBrowser() {
    m_assets->clear();
    const rmj_u32 n = rmj_editor_asset_count(m_ed);
    for (rmj_u32 i = 0U; i < n; ++i) {
        rmj_editor_asset_info info;
        if (!rmj_editor_asset_at(m_ed, i, &info)) continue;
        auto* it = new QListWidgetItem(QString("%1  [%2]")
                                       .arg(QString::fromUtf8(info.logical_key))
                                       .arg(info.id.value, 16, 16, QChar('0')));
        it->setData(Qt::UserRole, QVariant::fromValue<qulonglong>(info.id.value));
        m_assets->addItem(it);
    }
}

void MainWindow::addReflectedFieldsFor(const char* compName) {
    const rmj_reflect_registry* reg = rmj_editor_reflect(m_ed);
    const rmj_type_desc* td = rmj_reflect_find_by_name(reg, compName);
    if (!td) return;

    auto* box = new QGroupBox(QString::fromUtf8(compName), m_inspectorRoot);
    auto* form = new QFormLayout(box);
    const rmj_entity_uuid uuid = m_selected;

    for (rmj_u32 fi = 0U; fi < td->field_count; ++fi) {
        const rmj_field_desc* f = &td->fields[fi];
        const bool ro = (f->flags & RMJ_FIELD_FLAG_READ_ONLY) != 0U;
        const QString label = f->meta.display_name
            ? QString::fromUtf8(f->meta.display_name)
            : QString::fromUtf8(f->name);
        rmj_variant val = {};
        if (!rmj_result_is_ok(rmj_editor_entity_get_property(m_ed, uuid, compName, f->name, &val))) {
            continue;
        }

        if (f->type == RMJ_FIELD_BOOL) {
            auto* cb = new QCheckBox(box);
            cb->setChecked(val.val.b);
            cb->setEnabled(!ro && !rmj_editor_is_pie_active(m_ed));
            const QString fname = QString::fromUtf8(f->name);
            const QString cname = QString::fromUtf8(compName);
            connect(cb, &QCheckBox::toggled, this, [this, uuid, cname, fname](bool checked) {
                rmj_variant v = {};
                v.type = RMJ_FIELD_BOOL;
                v.val.b = checked;
                (void)rmj_editor_cmd_set_property(m_ed, uuid, cname.toUtf8().constData(), fname.toUtf8().constData(), &v);
                QTimer::singleShot(0, this, &MainWindow::refreshAll);
            });
            form->addRow(label, cb);
        } else if (f->type == RMJ_FIELD_F32) {
            auto* sp = new QDoubleSpinBox(box);
            sp->setRange(f->flags & RMJ_FIELD_FLAG_CLAMPED ? f->meta.clamp_min : -1e6,
                         f->flags & RMJ_FIELD_FLAG_CLAMPED ? f->meta.clamp_max : 1e6);
            sp->setDecimals(3);
            sp->setValue(val.val.f64);
            sp->setEnabled(!ro && !rmj_editor_is_pie_active(m_ed));
            const QString fname = QString::fromUtf8(f->name);
            const QString cname = QString::fromUtf8(compName);
            connect(sp, &QDoubleSpinBox::editingFinished, this, [this, sp, uuid, cname, fname]() {
                rmj_variant v = {};
                v.type = RMJ_FIELD_F32;
                v.val.f64 = sp->value();
                (void)rmj_editor_cmd_set_property(m_ed, uuid, cname.toUtf8().constData(), fname.toUtf8().constData(), &v);
                QTimer::singleShot(0, this, &MainWindow::refreshAll);
            });
            form->addRow(label, sp);
        } else if (f->type == RMJ_FIELD_VEC3) {
            auto* rowW = new QWidget(box);
            auto* rowL = new QHBoxLayout(rowW);
            rowL->setContentsMargins(0, 0, 0, 0);
            const float comps[3] = { val.val.v3.x, val.val.v3.y, val.val.v3.z };
            const QString fname = QString::fromUtf8(f->name);
            const QString cname = QString::fromUtf8(compName);
            for (int axis = 0; axis < 3; ++axis) {
                auto* sp = new QDoubleSpinBox(rowW);
                sp->setRange(-1e5, 1e5);
                sp->setDecimals(2);
                sp->setValue(comps[axis]);
                sp->setEnabled(!ro && !rmj_editor_is_pie_active(m_ed));
                connect(sp, &QDoubleSpinBox::editingFinished, this, [this, sp, uuid, cname, fname, axis]() {
                    rmj_variant cur = {};
                    if (!rmj_result_is_ok(rmj_editor_entity_get_property(
                            m_ed, uuid, cname.toUtf8().constData(), fname.toUtf8().constData(), &cur))) return;
                    if (axis == 0) cur.val.v3.x = static_cast<float>(sp->value());
                    if (axis == 1) cur.val.v3.y = static_cast<float>(sp->value());
                    if (axis == 2) cur.val.v3.z = static_cast<float>(sp->value());
                    (void)rmj_editor_cmd_set_property(m_ed, uuid, cname.toUtf8().constData(), fname.toUtf8().constData(), &cur);
                    QTimer::singleShot(0, this, &MainWindow::refreshAll);
                });
                rowL->addWidget(sp);
            }
            form->addRow(label, rowW);
        } else if (f->type == RMJ_FIELD_STRUCT) {
            const rmj_type_desc* subTd = rmj_reflect_find_by_id(reg, f->sub_type_id);
            if (!subTd) continue;
            for (rmj_u32 sfi = 0U; sfi < subTd->field_count; ++sfi) {
                const rmj_field_desc* sf = &subTd->fields[sfi];
                if (sf->type != RMJ_FIELD_VEC3 && sf->type != RMJ_FIELD_QUAT) continue;
                const QString path = QString("%1.%2").arg(QString::fromUtf8(f->name), QString::fromUtf8(sf->name));
                const QString slabel = sf->meta.display_name ? QString::fromUtf8(sf->meta.display_name) : path;
                const bool sro = ro || ((sf->flags & RMJ_FIELD_FLAG_READ_ONLY) != 0U);
                rmj_variant sval = {};
                if (!rmj_result_is_ok(rmj_editor_entity_get_property(
                        m_ed, uuid, compName, path.toUtf8().constData(), &sval))) continue;
                auto* rowW = new QWidget(box);
                auto* rowL = new QHBoxLayout(rowW);
                rowL->setContentsMargins(0, 0, 0, 0);
                const int ncomp = (sf->type == RMJ_FIELD_QUAT) ? 4 : 3;
                const float comps[4] = {
                    (sf->type == RMJ_FIELD_QUAT) ? sval.val.quat.x : sval.val.v3.x,
                    (sf->type == RMJ_FIELD_QUAT) ? sval.val.quat.y : sval.val.v3.y,
                    (sf->type == RMJ_FIELD_QUAT) ? sval.val.quat.z : sval.val.v3.z,
                    (sf->type == RMJ_FIELD_QUAT) ? sval.val.quat.w : 0.0f
                };
                const QString cname = QString::fromUtf8(compName);
                const bool isQuat = (sf->type == RMJ_FIELD_QUAT);
                for (int axis = 0; axis < ncomp; ++axis) {
                    auto* sp = new QDoubleSpinBox(rowW);
                    sp->setRange(isQuat ? -1.0 : -1e5, isQuat ? 1.0 : 1e5);
                    sp->setDecimals(isQuat ? 3 : 2);
                    sp->setSingleStep(isQuat ? 0.05 : 0.1);
                    sp->setValue(comps[axis]);
                    sp->setEnabled(!sro && !rmj_editor_is_pie_active(m_ed));
                    connect(sp, &QDoubleSpinBox::editingFinished, this, [this, sp, uuid, cname, path, axis, isQuat]() {
                        rmj_variant cur = {};
                        if (!rmj_result_is_ok(rmj_editor_entity_get_property(
                                m_ed, uuid, cname.toUtf8().constData(), path.toUtf8().constData(), &cur))) return;
                        const float nv = static_cast<float>(sp->value());
                        if (isQuat) {
                            if (axis == 0) cur.val.quat.x = nv;
                            if (axis == 1) cur.val.quat.y = nv;
                            if (axis == 2) cur.val.quat.z = nv;
                            if (axis == 3) cur.val.quat.w = nv;
                            cur.val.quat = rmj_quat_norm(cur.val.quat);
                        } else {
                            if (axis == 0) cur.val.v3.x = nv;
                            if (axis == 1) cur.val.v3.y = nv;
                            if (axis == 2) cur.val.v3.z = nv;
                        }
                        const rmj_result r = rmj_editor_cmd_set_property(
                            m_ed, uuid, cname.toUtf8().constData(), path.toUtf8().constData(), &cur);
                        if (!rmj_result_is_ok(r)) appendLogLine(QString("Set %1 failed: %2").arg(path, rmj_result_str(r)));
                        QTimer::singleShot(0, this, &MainWindow::refreshAll);
                    });
                    rowL->addWidget(sp);
                }
                form->addRow(slabel, rowW);
            }
        } else if (f->type == RMJ_FIELD_ENUM) {
            const rmj_enum_desc* ed = rmj_reflect_find_enum_by_id(reg, f->sub_type_id);
            if (!ed) continue;
            auto* cb = new QComboBox(box);
            int curIdx = 0;
            for (rmj_u32 ei = 0U; ei < ed->entry_count; ++ei) {
                cb->addItem(QString::fromUtf8(ed->entries[ei].display_name ? ed->entries[ei].display_name : ed->entries[ei].name),
                            QVariant::fromValue<qlonglong>(ed->entries[ei].value));
                if (ed->entries[ei].value == val.val.i64) curIdx = static_cast<int>(ei);
            }
            cb->setCurrentIndex(curIdx);
            cb->setEnabled(!ro && !rmj_editor_is_pie_active(m_ed));
            const QString fname = QString::fromUtf8(f->name);
            const QString cname = QString::fromUtf8(compName);
            connect(cb, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, cb, uuid, cname, fname](int idx) {
                if (idx < 0) return;
                rmj_variant v = {};
                v.type = RMJ_FIELD_ENUM;
                v.val.i64 = cb->itemData(idx).toLongLong();
                const rmj_result r = rmj_editor_cmd_set_property(
                    m_ed, uuid, cname.toUtf8().constData(), fname.toUtf8().constData(), &v);
                if (!rmj_result_is_ok(r)) appendLogLine(QString("Set %1 failed: %2").arg(fname, rmj_result_str(r)));
                QTimer::singleShot(0, this, &MainWindow::refreshAll);
            });
            form->addRow(label, cb);
        } else if (f->type == RMJ_FIELD_ASSET_ID) {
            form->addRow(label, new QLabel(QString("0x%1").arg(val.val.u64, 16, 16, QChar('0')), box));
        }
    }
    m_inspectorLayout->addWidget(box);
}

void MainWindow::rebuildInspector() {
    while (QLayoutItem* child = m_inspectorLayout->takeAt(0)) {
        if (QWidget* w = child->widget()) w->deleteLater();
        delete child;
    }
    if (m_selected == RMJ_ENTITY_UUID_INVALID || !rmj_editor_entity_name(m_ed, m_selected)) {
        m_inspectorLayout->addWidget(new QLabel("No entity selected.", m_inspectorRoot));
        return;
    }

    auto* nameEdit = new QLineEdit(QString::fromUtf8(rmj_editor_entity_name(m_ed, m_selected)), m_inspectorRoot);
    nameEdit->setEnabled(!rmj_editor_is_pie_active(m_ed));
    const rmj_entity_uuid uuid = m_selected;
    connect(nameEdit, &QLineEdit::editingFinished, this, [this, nameEdit, uuid]() {
        const rmj_result r = rmj_editor_cmd_set_entity_name(m_ed, uuid, nameEdit->text().toUtf8().constData());
        if (!rmj_result_is_ok(r)) appendLogLine(QString("Rename failed: %1").arg(rmj_result_str(r)));
        QTimer::singleShot(0, this, &MainWindow::refreshAll);
    });
    m_inspectorLayout->addWidget(nameEdit);

    if (rmj_editor_entity_has_component(m_ed, m_selected, RMJ_EDITOR_COMP_TRANSFORM)) {
        addReflectedFieldsFor(RMJ_EDITOR_COMP_TRANSFORM);
    }
    if (rmj_editor_entity_has_component(m_ed, m_selected, RMJ_EDITOR_COMP_MESH)) {
        addReflectedFieldsFor(RMJ_EDITOR_COMP_MESH);
    }
    if (rmj_editor_entity_has_component(m_ed, m_selected, RMJ_EDITOR_COMP_BODY)) {
        addReflectedFieldsFor(RMJ_EDITOR_COMP_BODY);
    } else if (!rmj_editor_is_pie_active(m_ed)) {
        auto* addBody = new QPushButton("+ Add RigidBody Component", m_inspectorRoot);
        connect(addBody, &QPushButton::clicked, this, &MainWindow::onAddBodyComponent);
        m_inspectorLayout->addWidget(addBody);
    }
}

void MainWindow::onNewProject() {
    const QString dir = QFileDialog::getExistingDirectory(this, "Select Empty Project Directory");
    if (dir.isEmpty()) return;
    bool ok = false;
    const QString name = QInputDialog::getText(this, "New Project", "Project Name:", QLineEdit::Normal, "MyGame", &ok);
    if (!ok || name.isEmpty()) return;
    const rmj_result r = rmj_editor_new_project(m_ed, dir.toUtf8().constData(), name.toUtf8().constData());
    if (!rmj_result_is_ok(r)) {
        QMessageBox::warning(this, "Error", rmj_result_str(r));
        return;
    }
    m_selected = RMJ_ENTITY_UUID_INVALID;
    refreshAll();
}

void MainWindow::onOpenProject() {
    const QString file = QFileDialog::getOpenFileName(this, "Open Project", {}, "Ramanuj Project (*.rmjproj)");
    if (file.isEmpty()) return;
    const rmj_result r = rmj_editor_open_project(m_ed, file.toUtf8().constData());
    if (!rmj_result_is_ok(r)) {
        QMessageBox::warning(this, "Error", rmj_result_str(r));
        return;
    }
    m_selected = RMJ_ENTITY_UUID_INVALID;
    refreshAll();
}

void MainWindow::onSaveProject() {
    const rmj_result r = rmj_editor_save_project(m_ed);
    if (!rmj_result_is_ok(r)) QMessageBox::warning(this, "Error", rmj_result_str(r));
    else appendLogLine("Saved project.");
}

void MainWindow::onImportGlb() {
    const QString file = QFileDialog::getOpenFileName(this, "Import glTF Binary", {}, "glTF Binary (*.glb)");
    if (file.isEmpty()) return;
    const QString baseName = QFileInfo(file).baseName();
    const QString key = QString("meshes/%1.rmjmesh").arg(baseName);
    rmj_editor_gltf_import_summary sum{};
    const rmj_result r = rmj_editor_import_glb_scene(
        m_ed, file.toUtf8().constData(), key.toUtf8().constData(), true, &sum);
    if (!rmj_result_is_ok(r)) {
        QMessageBox::warning(this, "Import Failed", rmj_result_str(r));
    } else {
        if (sum.root_entity_uuid != RMJ_ENTITY_UUID_INVALID) m_selected = sum.root_entity_uuid;
        appendLogLine(QString("Imported %1 -> 0x%2 (meshes=%3 mats=%4 tex=%5 entities=%6)")
                          .arg(key)
                          .arg(sum.primary_mesh_id.value, 16, 16, QChar('0'))
                          .arg(sum.meshes_imported)
                          .arg(sum.materials_imported)
                          .arg(sum.textures_imported)
                          .arg(sum.entities_spawned));
    }
    refreshAll();
}

void MainWindow::onAddEntity() {
    rmj_entity_uuid uuid = RMJ_ENTITY_UUID_INVALID;
    const rmj_result r = rmj_editor_cmd_create_entity(m_ed, "Entity", m_selected, &uuid);
    if (rmj_result_is_ok(r)) m_selected = uuid;
    else appendLogLine(QString("Create Entity failed: %1").arg(rmj_result_str(r)));
    refreshAll();
}

void MainWindow::onDeleteEntity() {
    if (m_selected == RMJ_ENTITY_UUID_INVALID) return;
    const rmj_result r = rmj_editor_cmd_destroy_entity(m_ed, m_selected);
    if (rmj_result_is_ok(r)) m_selected = RMJ_ENTITY_UUID_INVALID;
    else appendLogLine(QString("Delete Entity failed: %1").arg(rmj_result_str(r)));
    refreshAll();
}

void MainWindow::onUndo() {
    const rmj_result r = rmj_editor_undo(m_ed);
    if (!rmj_result_is_ok(r)) appendLogLine(QString("Undo failed: %1").arg(rmj_result_str(r)));
    refreshAll();
}

void MainWindow::onRedo() {
    const rmj_result r = rmj_editor_redo(m_ed);
    if (!rmj_result_is_ok(r)) appendLogLine(QString("Redo failed: %1").arg(rmj_result_str(r)));
    refreshAll();
}

void MainWindow::onPiePlay() {
    const rmj_result r = rmj_editor_pie_start(m_ed);
    if (rmj_result_is_ok(r)) {
        m_piePaused = false;
        m_pieTimer->start();
        appendLogLine("PIE started (authoring snapshot captured).");
    } else {
        appendLogLine(QString("PIE start failed: %1").arg(rmj_result_str(r)));
    }
    refreshAll();
}

void MainWindow::onPiePause() {
    if (!rmj_editor_is_pie_active(m_ed)) return;
    m_piePaused = !m_piePaused;
    rmj_editor_pie_set_paused(m_ed, m_piePaused);
    if (m_piePaused) m_pieTimer->stop();
    else m_pieTimer->start();
}

void MainWindow::onPieStep() {
    if (!rmj_editor_is_pie_active(m_ed)) return;
    const rmj_result r = rmj_editor_pie_step_once(m_ed);
    if (!rmj_result_is_ok(r)) appendLogLine(QString("PIE step failed: %1").arg(rmj_result_str(r)));
    m_viewport->refreshScene();
    rebuildInspector();
    updateWindowTitle();
}

void MainWindow::onPieStop() {
    m_pieTimer->stop();
    m_piePaused = false;
    const rmj_result r = rmj_editor_pie_stop(m_ed);
    if (rmj_result_is_ok(r)) {
        appendLogLine("PIE stopped (authoring state restored).");
    } else {
        appendLogLine(QString("PIE stop failed: %1").arg(rmj_result_str(r)));
    }
    refreshAll();
}

void MainWindow::onPieTick() {
    if (!rmj_editor_is_pie_active(m_ed)) { m_pieTimer->stop(); m_piePaused = false; return; }
    if (m_piePaused) return;
    const rmj_result r = rmj_editor_pie_step(m_ed, 1.0f / 60.0f);
    if (!rmj_result_is_ok(r)) appendLogLine(QString("PIE tick error: %1").arg(rmj_result_str(r)));
    m_viewport->refreshScene();
}

void MainWindow::onAssignSelectedAsset() {
    if (m_selected == RMJ_ENTITY_UUID_INVALID) return;
    auto* cur = m_assets->currentItem();
    if (!cur) return;
    const rmj_asset_id id{ static_cast<rmj_u64>(cur->data(Qt::UserRole).toULongLong()) };
    rmj_asset_id existingMat = RMJ_ASSET_ID_INVALID;
    rmj_variant vMat = {};
    if (rmj_result_is_ok(rmj_editor_entity_get_property(
            m_ed, m_selected, RMJ_EDITOR_COMP_MESH, "material_id", &vMat)) &&
        vMat.type == RMJ_FIELD_ASSET_ID) {
        existingMat.value = vMat.val.u64;
    }
    const rmj_result r = rmj_editor_cmd_assign_mesh(m_ed, m_selected, id, existingMat);
    if (!rmj_result_is_ok(r)) appendLogLine(QString("Assign Mesh failed: %1").arg(rmj_result_str(r)));
    refreshAll();
}

void MainWindow::onAddBodyComponent() {
    if (m_selected == RMJ_ENTITY_UUID_INVALID) return;
    const rmj_result r = rmj_editor_cmd_add_component(m_ed, m_selected, RMJ_EDITOR_COMP_BODY);
    if (!rmj_result_is_ok(r)) appendLogLine(QString("Add RigidBody failed: %1").arg(rmj_result_str(r)));
    refreshAll();
}

void MainWindow::onOutlinerSelectionChanged() {
    if (m_rebuilding) return;
    const auto sel = m_outliner->selectedItems();
    m_selected = sel.isEmpty()
        ? RMJ_ENTITY_UUID_INVALID
        : static_cast<rmj_entity_uuid>(sel.first()->data(0, Qt::UserRole).toULongLong());
    m_viewport->setSelectedEntity(m_selected);
    rebuildInspector();
}
