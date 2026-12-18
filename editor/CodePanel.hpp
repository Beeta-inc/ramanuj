#pragma once

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFrame>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QSplitter>
#include <QSyntaxHighlighter>
#include <QTextCharFormat>
#include <QTextStream>
#include <QVBoxLayout>
#include <QWidget>
#include <functional>

#include "StudioIcons.hpp"

namespace rmj_ui {

class CodeSyntaxHighlighter : public QSyntaxHighlighter {
public:
    explicit CodeSyntaxHighlighter(QTextDocument* doc) : QSyntaxHighlighter(doc) {
        QTextCharFormat kwFmt;
        kwFmt.setForeground(QColor(192, 132, 252));
        kwFmt.setFontWeight(QFont::Bold);
        const char* kws[] = {
            "void", "float", "double", "int", "uint", "u32", "f32", "i32", "bool", "char",
            "vec2", "vec3", "vec4", "mat4", "struct", "class", "public", "private",
            "protected", "const", "static", "inline", "return", "if", "else", "for",
            "while", "switch", "case", "break", "continue", "layout", "uniform",
            "in", "out", "auto", "override", "nullptr", "true", "false"
        };
        for (const char* kw : kws) {
            m_rules.push_back({QRegularExpression(QString("\\b%1\\b").arg(kw)), kwFmt});
        }

        QTextCharFormat preFmt;
        preFmt.setForeground(QColor(96, 165, 250));
        m_rules.push_back({QRegularExpression("^\\s*#[^\\n]*"), preFmt});

        QTextCharFormat numFmt;
        numFmt.setForeground(QColor(251, 191, 36));
        m_rules.push_back({QRegularExpression("\\b[0-9]+(\\.[0-9]+)?[fFuU]?\\b"), numFmt});

        QTextCharFormat strFmt;
        strFmt.setForeground(QColor(74, 222, 128));
        m_rules.push_back({QRegularExpression("\"[^\"]*\""), strFmt});

        QTextCharFormat cmtFmt;
        cmtFmt.setForeground(QColor(113, 124, 145));
        m_rules.push_back({QRegularExpression("//[^\\n]*"), cmtFmt});
    }

protected:
    void highlightBlock(const QString& text) override {
        for (const auto& r : m_rules) {
            QRegularExpressionMatchIterator it = r.re.globalMatch(text);
            while (it.hasNext()) {
                QRegularExpressionMatch m = it.next();
                setFormat(m.capturedStart(), m.capturedLength(), r.fmt);
            }
        }
    }

private:
    struct Rule { QRegularExpression re; QTextCharFormat fmt; };
    std::vector<Rule> m_rules;
};

/**
 * Unreal Engine Live-Coding & Shader Code IDE Panel.
 * Opens workspace shaders (.vert/.frag), C11 headers/sources, and C++ editor modules,
 * supports Save & Live GLSL Hot-Reload, plus real GNU Make compiler integration.
 */
class CodePanel : public QWidget {
public:
    explicit CodePanel(QWidget* parent = nullptr) : QWidget(parent) {
        auto* rootV = new QVBoxLayout(this);
        rootV->setContentsMargins(6, 6, 6, 6);
        rootV->setSpacing(6);

        /* Top Action Bar */
        auto* topRow = new QHBoxLayout();
        topRow->setSpacing(6);
        m_activePathLbl = new QLabel("Select a shader or C/C++ source file", this);
        m_activePathLbl->setStyleSheet("color: #93c5fd; font-weight: 700; font-family: Monospace;");
        topRow->addWidget(m_activePathLbl, 1);

        auto* newClassBtn = new QPushButton("+ New Actor Header", this);
        newClassBtn->setToolTip("Generate a starter C++ Actor script header under scripts/");
        connect(newClassBtn, &QPushButton::clicked, this, [this]() { onCreateNewScript(); });
        topRow->addWidget(newClassBtn);

        auto* saveBtn = new QPushButton("Save File", this);
        saveBtn->setIcon(makeStudioIcon(StudioIcon::Save));
        connect(saveBtn, &QPushButton::clicked, this, [this]() { saveCurrentFile(); });
        topRow->addWidget(saveBtn);

        auto* hotReloadBtn = new QPushButton("Save && Hot-Reload GLSL", this);
        hotReloadBtn->setIcon(makeStudioIcon(StudioIcon::Shaders, QColor(147, 197, 253)));
        connect(hotReloadBtn, &QPushButton::clicked, this, [this]() {
            saveCurrentFile();
            if (m_onReloadShaders) m_onReloadShaders();
            appendBuildLog("[Hot-Reload] Requested live GLSL/SPIR-V pipeline reload.");
        });
        topRow->addWidget(hotReloadBtn);

        m_compileBtn = new QPushButton("Live Compile (make -j4)", this);
        m_compileBtn->setObjectName("accentBtn");
        m_compileBtn->setIcon(makeStudioIcon(StudioIcon::Command, Qt::white));
        connect(m_compileBtn, &QPushButton::clicked, this, [this]() { runLiveCompile(); });
        topRow->addWidget(m_compileBtn);
        rootV->addLayout(topRow);

        /* Split Body: File Explorer | Source Editor | Compiler Output */
        auto* spl = new QSplitter(Qt::Horizontal, this);

        m_fileList = new QListWidget(spl);
        m_fileList->setMaximumWidth(260);
        connect(m_fileList, &QListWidget::currentItemChanged, this, [this](QListWidgetItem* cur, QListWidgetItem*) {
            if (cur && cur->data(Qt::UserRole).isValid()) {
                loadFile(cur->data(Qt::UserRole).toString());
            }
        });
        spl->addWidget(m_fileList);

        auto* codeSplit = new QSplitter(Qt::Horizontal, spl);
        m_editor = new QPlainTextEdit(codeSplit);
        QFont cf("Monospace", 9);
        cf.setStyleHint(QFont::Monospace);
        m_editor->setFont(cf);
        m_editor->setLineWrapMode(QPlainTextEdit::NoWrap);
        new CodeSyntaxHighlighter(m_editor->document());
        codeSplit->addWidget(m_editor);

        m_buildLog = new QPlainTextEdit(codeSplit);
        m_buildLog->setReadOnly(true);
        m_buildLog->setFont(cf);
        m_buildLog->setPlainText("Compiler & Live Shader Console Ready.\nEdit shaders/raster.frag and click 'Save & Hot-Reload GLSL', or click 'Live Compile (make -j4)'.");
        codeSplit->addWidget(m_buildLog);
        codeSplit->setSizes({760, 420});

        spl->addWidget(codeSplit);
        spl->setSizes({240, 1180});
        rootV->addWidget(spl, 1);

        m_proc = new QProcess(this);
        connect(m_proc, &QProcess::readyReadStandardOutput, this, [this]() {
            appendBuildLog(QString::fromUtf8(m_proc->readAllStandardOutput()).trimmed());
        });
        connect(m_proc, &QProcess::readyReadStandardError, this, [this]() {
            appendBuildLog(QString::fromUtf8(m_proc->readAllStandardError()).trimmed());
        });
        connect(m_proc, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this, [this](int code, QProcess::ExitStatus) {
            m_compileBtn->setEnabled(true);
            m_compileBtn->setText("Live Compile (make -j4)");
            appendBuildLog(code == 0 ? "[BUILD SUCCEEDED] Exit code 0" : QString("[BUILD FAILED] Exit code %1").arg(code));
        });

        refreshFileTree();
    }

    void setReloadShadersCallback(std::function<void()> cb) { m_onReloadShaders = std::move(cb); }

    void refreshFileTree() {
        m_fileList->clear();
        auto addGroup = [this](const QString& dirPath, const QStringList& filters, const QColor& icoCol) {
            QDir d(dirPath);
            if (!d.exists()) return;
            for (const QString& fn : d.entryList(filters, QDir::Files, QDir::Name)) {
                QString rel = dirPath + "/" + fn;
                auto* it = new QListWidgetItem(makeStudioIcon(StudioIcon::Command, icoCol), rel);
                it->setData(Qt::UserRole, rel);
                m_fileList->addItem(it);
            }
        };
        addGroup("shaders", {"*.vert", "*.frag", "*.glsl"}, QColor(192, 132, 252));
        addGroup("include/ramanuj", {"*.h"}, QColor(56, 189, 248));
        addGroup("include/ramanuj/render", {"mesh.h", "rhi.h", "bvh.h"}, QColor(56, 189, 248));
        addGroup("src", {"engine.c", "main.c"}, QColor(74, 222, 128));
        addGroup("src/render", {"mesh.c"}, QColor(74, 222, 128));
        addGroup("editor", {"*.hpp"}, QColor(251, 191, 36));
        addGroup("scripts", {"*.hpp", "*.h", "*.cpp"}, QColor(147, 197, 253));

        if (m_fileList->count() > 0) {
            m_fileList->setCurrentRow(0);
        }
    }

private:
    void loadFile(const QString& path) {
        QFile f(path);
        if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) return;
        QTextStream in(&f);
        m_activePath = path;
        m_activePathLbl->setText(path);
        m_editor->setPlainText(in.readAll());
    }

    bool saveCurrentFile() {
        if (m_activePath.isEmpty()) return false;
        QFile f(m_activePath);
        if (!f.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
            appendBuildLog(QString("[Error] Failed to write %1").arg(m_activePath));
            return false;
        }
        QTextStream out(&f);
        out << m_editor->toPlainText();
        appendBuildLog(QString("[Saved] %1").arg(m_activePath));
        return true;
    }

    void onCreateNewScript() {
        bool ok = false;
        QString cls = QInputDialog::getText(this, "New C++ Actor Class", "Actor Class Name:", QLineEdit::Normal, "MyCustomActor", &ok);
        cls = cls.trimmed();
        if (!ok || cls.isEmpty()) return;
        QDir().mkpath("scripts");
        QString path = QString("scripts/%1.hpp").arg(cls);
        QFile f(path);
        if (f.open(QIODevice::WriteOnly | QIODevice::Text)) {
            QTextStream out(&f);
            out << "#pragma once\n#include \"ramanuj/engine.h\"\n\nclass " << cls << " {\npublic:\n"
                << "    void onBeginPlay(rmj_engine* eng, u32 entityId) { (void)eng; (void)entityId; }\n"
                << "    void onTick(rmj_engine* eng, u32 entityId, f32 dt) { (void)eng; (void)entityId; (void)dt; }\n"
                << "};\n";
            f.close();
            refreshFileTree();
            loadFile(path);
            appendBuildLog(QString("[Created] %1").arg(path));
        }
    }

    void runLiveCompile() {
        saveCurrentFile();
        if (m_proc->state() != QProcess::NotRunning) return;
        m_compileBtn->setEnabled(false);
        m_compileBtn->setText("Compiling...");
        appendBuildLog("$ make -j4 all");
        m_proc->start("make", {"-j4", "all"});
    }

    void appendBuildLog(const QString& line) {
        if (line.isEmpty()) return;
        m_buildLog->appendPlainText(line);
    }

    QListWidget* m_fileList = nullptr;
    QPlainTextEdit* m_editor = nullptr;
    QPlainTextEdit* m_buildLog = nullptr;
    QLabel* m_activePathLbl = nullptr;
    QPushButton* m_compileBtn = nullptr;
    QProcess* m_proc = nullptr;
    QString m_activePath;
    std::function<void()> m_onReloadShaders;
};

} // namespace rmj_ui
