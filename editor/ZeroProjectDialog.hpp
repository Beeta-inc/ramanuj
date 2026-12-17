#pragma once

#include <QDialog>
#include <QDir>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QFileDialog>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMimeData>
#include <QPainter>
#include <QPixmap>
#include <QPushButton>
#include <QUrl>
#include <QVBoxLayout>

#include "BrandAssets.hpp"
#include "StudioIcons.hpp"

namespace rmj_ui {

enum class ProjectTemplateChoice {
    None = 0,
    BlankZero,
    ZeroAndImport,
    StudioLookDev,
    DemoShowcase,
    OpenMapFile,
    DropImportFile
};

class ZeroProjectDialog : public QDialog {
public:
    explicit ZeroProjectDialog(QWidget* parent = nullptr)
        : ZeroProjectDialog(QString("Vulkan / OpenGL HDR PBR"), parent) {}

    ZeroProjectDialog(const QString& gpuBadgeText, QWidget* parent = nullptr)
        : QDialog(parent) {
        setWindowTitle("Ramanuj Studio — Project & Workspace Hub");
        resize(880, 560);
        setModal(true);
        setAcceptDrops(true);

        auto* outerH = new QHBoxLayout(this);
        outerH->setContentsMargins(14, 14, 14, 14);
        outerH->setSpacing(14);

        /* Left Blender-Style Dark Brand & Recent Maps Sidebar */
        auto* sideCard = new QFrame(this);
        sideCard->setObjectName("ueSection");
        sideCard->setFixedWidth(230);
        auto* sv = new QVBoxLayout(sideCard);
        sv->setContentsMargins(12, 14, 12, 12);
        sv->setSpacing(10);

        auto* brandRow = new QHBoxLayout();
        brandRow->setSpacing(10);
        auto* logoLbl = new QLabel(sideCard);
        QIcon ico = buildMonogramIcon();
        if (!ico.isNull()) logoLbl->setPixmap(ico.pixmap(40, 40));
        brandRow->addWidget(logoLbl);
        auto* bCol = new QVBoxLayout();
        bCol->setSpacing(1);
        auto* bTitle = new QLabel("RAMANUJ", sideCard);
        bTitle->setStyleSheet("font-size: 14px; font-weight: 800; letter-spacing: 0.8px; color: #f4f4f5;");
        auto* bVer = new QLabel("C11 · Qt6 Studio Core", sideCard);
        bVer->setStyleSheet("font-size: 10px; color: #93c5fd; font-weight: 600;");
        bCol->addWidget(bTitle);
        bCol->addWidget(bVer);
        brandRow->addLayout(bCol, 1);
        sv->addLayout(brandRow);

        auto* gpuPill = new QLabel(gpuBadgeText, sideCard);
        gpuPill->setWordWrap(true);
        gpuPill->setStyleSheet(
            "background-color: #12151c; color: #9ca3af; border: 1px solid #262b38; "
            "border-radius: 4px; padding: 6px 8px; font-size: 10px;"
        );
        sv->addWidget(gpuPill);

        auto* recHdr = new QLabel("WORKSPACE MAPS (.rmjmap)", sideCard);
        recHdr->setStyleSheet("color: #9ca3af; font-size: 10px; font-weight: 700; margin-top: 4px;");
        sv->addWidget(recHdr);

        m_recentMapsList = new QListWidget(sideCard);
        m_recentMapsList->setAlternatingRowColors(true);
        QDir cwd(QDir::currentPath());
        QStringList maps = cwd.entryList({"*.rmjmap"}, QDir::Files);
        for (const QString& mf : maps) {
            auto* it = new QListWidgetItem(makeStudioIcon(StudioIcon::Level, QColor(251, 191, 36)), mf);
            it->setData(Qt::UserRole, cwd.filePath(mf));
            m_recentMapsList->addItem(it);
        }
        if (maps.isEmpty()) {
            auto* emptyIt = new QListWidgetItem("No .rmjmap files yet");
            emptyIt->setFlags(Qt::NoItemFlags);
            m_recentMapsList->addItem(emptyIt);
        }
        connect(m_recentMapsList, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* it) {
            if (it && it->data(Qt::UserRole).isValid()) {
                m_selectedPath = it->data(Qt::UserRole).toString();
                m_choice = ProjectTemplateChoice::OpenMapFile;
                accept();
            }
        });
        sv->addWidget(m_recentMapsList, 1);

        auto* openDiskBtn = new QPushButton("Open .rmjmap...", sideCard);
        openDiskBtn->setIcon(makeStudioIcon(StudioIcon::Content));
        connect(openDiskBtn, &QPushButton::clicked, this, [this]() {
            QString p = QFileDialog::getOpenFileName(this, "Open Ramanuj Map", QString(), "Ramanuj Map (*.rmjmap);;All Files (*)");
            if (!p.isEmpty()) {
                m_selectedPath = p;
                m_choice = ProjectTemplateChoice::OpenMapFile;
                accept();
            }
        });
        sv->addWidget(openDiskBtn);

        auto* tourBtn = new QPushButton("Interactive Tour Guide", sideCard);
        tourBtn->setIcon(makeStudioIcon(StudioIcon::Tour, QColor(147, 197, 253)));
        connect(tourBtn, &QPushButton::clicked, this, [this]() {
            m_tourRequested = true;
            reject();
        });
        sv->addWidget(tourBtn);
        outerH->addWidget(sideCard);

        /* Right Main Templates + Actions Pane */
        auto* mainV = new QVBoxLayout();
        mainV->setSpacing(12);

        auto* hdrCol = new QVBoxLayout();
        hdrCol->setSpacing(2);
        auto* title = new QLabel("Start a New Zero Project or Template", this);
        title->setStyleSheet("font-size: 17px; font-weight: 800; color: #f4f4f5;");
        auto* sub = new QLabel("Pick a clean zero-object canvas, jump straight into Blender .obj/.glb import, or drop a file anywhere here.", this);
        sub->setStyleSheet("color: #9ca3af; font-size: 12px;");
        hdrCol->addWidget(title);
        hdrCol->addWidget(sub);
        mainV->addLayout(hdrCol);

        auto* grid = new QGridLayout();
        grid->setSpacing(10);

        auto makePreviewThumb = [](QColor c1, QColor c2, const QString& badge, StudioIcon ic) {
            QPixmap pm(300, 92);
            pm.fill(Qt::transparent);
            QPainter p(&pm);
            p.setRenderHint(QPainter::Antialiasing, true);

            QLinearGradient g(0, 0, 300, 92);
            g.setColorAt(0.0, c1);
            g.setColorAt(1.0, c2);
            p.setPen(QPen(QColor(56, 65, 82), 1.0));
            p.setBrush(g);
            p.drawRoundedRect(QRectF(1, 1, 298, 90), 6, 6);

            p.setPen(QPen(QColor(255, 255, 255, 24), 1.0));
            for (int i = -4; i <= 4; ++i) {
                p.drawLine(QPointF(150 + i * 15, 42), QPointF(150 + i * 44, 90));
            }
            p.drawLine(QPointF(12, 42), QPointF(288, 42));

            QIcon icon = makeStudioIcon(ic, QColor(240, 244, 250), 32);
            icon.paint(&p, QRect(16, 28, 34, 34));

            QFont bf = p.font();
            bf.setBold(true);
            bf.setPointSize(8);
            p.setFont(bf);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(12, 15, 22, 205));
            p.drawRoundedRect(QRectF(190, 10, 98, 20), 4, 4);
            p.setPen(QColor(147, 197, 253));
            p.drawText(QRectF(190, 10, 98, 20), Qt::AlignCenter, badge);
            return pm;
        };

        auto addCard = [&](int row, int col, ProjectTemplateChoice choice,
                           const QString& name, const QString& desc,
                           QColor c1, QColor c2, const QString& badge, StudioIcon ic, bool highlight) {
            auto* card = new QFrame(this);
            card->setObjectName("ueSection");
            if (highlight) {
                card->setStyleSheet("QFrame#ueSection { background-color: #192130; border: 1px solid #2b6cb0; border-radius: 6px; }");
            }
            auto* cv = new QVBoxLayout(card);
            cv->setContentsMargins(10, 10, 10, 10);
            cv->setSpacing(6);

            auto* thumb = new QLabel(card);
            thumb->setPixmap(makePreviewThumb(c1, c2, badge, ic));
            thumb->setScaledContents(true);
            thumb->setFixedHeight(86);
            cv->addWidget(thumb);

            auto* nm = new QLabel(name, card);
            nm->setStyleSheet("font-size: 13px; font-weight: 800; color: #f4f4f5;");
            auto* ds = new QLabel(desc, card);
            ds->setWordWrap(true);
            ds->setStyleSheet("color: #9ca3af; font-size: 11px;");
            cv->addWidget(nm);
            cv->addWidget(ds, 1);

            auto* openBtn = new QPushButton(QString("Open %1").arg(name), card);
            if (highlight) openBtn->setObjectName("accentBtn");
            openBtn->setIcon(makeStudioIcon(ic, Qt::white));
            connect(openBtn, &QPushButton::clicked, this, [this, choice]() {
                m_choice = choice;
                accept();
            });
            cv->addWidget(openBtn);
            grid->addWidget(card, row, col);
        };

        addCard(0, 0, ProjectTemplateChoice::BlankZero,
                "Blank Zero Project",
                "Pure 0-mesh empty canvas with clean key light & reference grid. Ideal for starting fresh.",
                QColor(22, 27, 36), QColor(14, 17, 24), "ZERO CANVAS", StudioIcon::Grid, true);

        addCard(0, 1, ProjectTemplateChoice::ZeroAndImport,
                "Zero + Import 3D Model",
                "Create a blank Zero scene and launch the Blender-grade .obj / .glb / .gltf importer.",
                QColor(24, 34, 48), QColor(15, 21, 30), "3D PIPELINE", StudioIcon::Import, false);

        addCard(1, 0, ProjectTemplateChoice::StudioLookDev,
                "Studio Look-Dev Stage",
                "Clean 36m neutral floor stage + calibrated lighting for evaluating imported PBR models.",
                QColor(30, 32, 38), QColor(18, 20, 26), "LOOK-DEV", StudioIcon::Mesh3D, false);

        addCard(1, 1, ProjectTemplateChoice::DemoShowcase,
                "Ramanuj PBR Showcase",
                "Full showcase arena with Cornell lights, terrain, skinned bipeds, glass & PBR textures.",
                QColor(32, 26, 36), QColor(18, 16, 24), "SHOWCASE", StudioIcon::Shaders, false);

        mainV->addLayout(grid, 1);

        auto* foot = new QHBoxLayout();
        auto* dropNote = new QLabel("Tip: Drag & drop .obj / .glb / .gltf / .rmjmap files directly onto this Hub or the 3D Viewport.", this);
        dropNote->setStyleSheet("color: #71717a; font-size: 11px;");
        foot->addWidget(dropNote, 1);
        auto* closeBtn = new QPushButton("Keep Current Scene", this);
        connect(closeBtn, &QPushButton::clicked, this, &QDialog::reject);
        foot->addWidget(closeBtn);
        mainV->addLayout(foot);

        outerH->addLayout(mainV, 1);
    }

    ProjectTemplateChoice choice() const { return m_choice; }
    QString selectedFilePath() const { return m_selectedPath; }
    bool tourRequested() const { return m_tourRequested; }

protected:
    void dragEnterEvent(QDragEnterEvent* e) override {
        if (e->mimeData() && e->mimeData()->hasUrls()) {
            e->acceptProposedAction();
        }
    }

    void dropEvent(QDropEvent* e) override {
        if (!e->mimeData() || !e->mimeData()->hasUrls()) return;
        for (const QUrl& u : e->mimeData()->urls()) {
            QString lp = u.toLocalFile();
            if (lp.endsWith(".rmjmap", Qt::CaseInsensitive)) {
                m_selectedPath = lp;
                m_choice = ProjectTemplateChoice::OpenMapFile;
                accept();
                return;
            }
            if (lp.endsWith(".obj", Qt::CaseInsensitive) ||
                lp.endsWith(".glb", Qt::CaseInsensitive) ||
                lp.endsWith(".gltf", Qt::CaseInsensitive)) {
                m_selectedPath = lp;
                m_choice = ProjectTemplateChoice::DropImportFile;
                accept();
                return;
            }
        }
    }

private:
    QListWidget* m_recentMapsList = nullptr;
    ProjectTemplateChoice m_choice = ProjectTemplateChoice::None;
    QString m_selectedPath;
    bool m_tourRequested = false;
};

} // namespace rmj_ui
