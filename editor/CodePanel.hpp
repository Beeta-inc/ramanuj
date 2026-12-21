#pragma once

#include <QCheckBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QSpinBox>
#include <QSplitter>
#include <QSyntaxHighlighter>
#include <QTabWidget>
#include <QTextCharFormat>
#include <QTextCursor>
#include <QTextStream>
#include <QVBoxLayout>
#include <QWidget>
#include <algorithm>
#include <cstring>
#include <functional>
#include <vector>

#include "StudioIcons.hpp"
#include "ramanuj/lang/rlang.h"

namespace rmj_ui {

class CodeSyntaxHighlighter : public QSyntaxHighlighter {
public:
    explicit CodeSyntaxHighlighter(QTextDocument* doc) : QSyntaxHighlighter(doc) {
        QTextCharFormat kwFmt;
        kwFmt.setForeground(QColor(192, 132, 252));
        kwFmt.setFontWeight(QFont::Bold);
        const char* kws[] = {
            "void", "float", "double", "int", "uint", "u32", "f32", "i32", "bool", "char",
            "vec2", "vec3", "vec4", "mat4", "dual3", "struct", "class", "public", "private",
            "protected", "const", "static", "inline", "return", "if", "else", "for",
            "while", "switch", "case", "break", "continue", "layout", "uniform",
            "in", "out", "auto", "override", "nullptr", "true", "false",
            "let", "fn", "kernel"
        };
        for (const char* kw : kws) {
            m_rules.push_back({QRegularExpression(QString("\\b%1\\b").arg(kw)), kwFmt});
        }

        QTextCharFormat biFmt;
        biFmt.setForeground(QColor(56, 189, 248));
        const char* bis[] = {
            "sin", "cos", "tan", "sqrt", "abs", "floor", "fract", "min", "max", "clamp",
            "pow", "mix", "smoothstep", "dot", "cross", "length", "normalize",
            "fbm2", "ridge_fbm2", "fbm3", "dual_x", "dual_y", "dual_z",
            "sin_d", "cos_d", "sqrt_d", "abs_d", "pow_d", "smoothstep_d",
            "fbm2_d", "ridge_fbm2_d", "sdf_sphere_d", "sdf_box_d", "sdf_smooth_union_d"
        };
        for (const char* bi : bis) {
            m_rules.push_back({QRegularExpression(QString("\\b%1\\b").arg(bi)), biFmt});
        }

        QTextCharFormat attrFmt;
        attrFmt.setForeground(QColor(244, 114, 182));
        attrFmt.setFontWeight(QFont::Bold);
        m_rules.push_back({QRegularExpression("@[A-Za-z_][A-Za-z0-9_]*"), attrFmt});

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
 * RamanujDSL Compiler, Parameter Manager, VM Inspector & GLSL/C Live-Coding IDE.
 */
class CodePanel : public QWidget {
public:
    explicit CodePanel(QWidget* parent = nullptr) : QWidget(parent) {
        auto* rootV = new QVBoxLayout(this);
        rootV->setContentsMargins(8, 8, 8, 8);
        rootV->setSpacing(6);

        /* Top Action Bar */
        auto* topRow = new QHBoxLayout();
        topRow->setSpacing(6);
        m_activePathLbl = new QLabel("Select a .rmjlang kernel, shader, or C/C++ source", this);
        m_activePathLbl->setStyleSheet("color: #93c5fd; font-weight: 700; font-family: Monospace;");
        topRow->addWidget(m_activePathLbl, 1);

        auto* newLangBtn = new QPushButton("+ New .rmjlang", this);
        newLangBtn->setToolTip("Create a starter RamanujDSL geometry/terrain/SDF kernel under scripts/");
        connect(newLangBtn, &QPushButton::clicked, this, [this]() { onCreateNewLangScript(); });
        topRow->addWidget(newLangBtn);

        auto* newClassBtn = new QPushButton("+ New Actor Header", this);
        newClassBtn->setToolTip("Generate a starter C++ Actor script header under scripts/");
        connect(newClassBtn, &QPushButton::clicked, this, [this]() { onCreateNewScript(); });
        topRow->addWidget(newClassBtn);

        auto* saveBtn = new QPushButton("Save", this);
        saveBtn->setIcon(makeStudioIcon(StudioIcon::Save));
        connect(saveBtn, &QPushButton::clicked, this, [this]() { saveCurrentFile(); });
        topRow->addWidget(saveBtn);

        m_evalLangBtn = new QPushButton("Compile .rmjlang", this);
        m_evalLangBtn->setObjectName("accentBtn");
        m_evalLangBtn->setIcon(makeStudioIcon(StudioIcon::Command, Qt::white));
        connect(m_evalLangBtn, &QPushButton::clicked, this, [this]() { compileActiveLang(true); });
        topRow->addWidget(m_evalLangBtn);

        auto* hotReloadBtn = new QPushButton("Hot-Reload GLSL", this);
        hotReloadBtn->setIcon(makeStudioIcon(StudioIcon::Shaders, QColor(147, 197, 253)));
        connect(hotReloadBtn, &QPushButton::clicked, this, [this]() {
            if (!saveCurrentFile()) {
                appendBuildLog("[Hot-Reload] Aborted: failed to save active file.");
                return;
            }
            bool ok = m_onReloadShaders ? m_onReloadShaders() : false;
            appendBuildLog(ok
                ? "[Hot-Reload] Compiled & loaded shaders/raster.frag override."
                : "[Hot-Reload] Shader compilation or reload failed — see engine log.");
        });
        topRow->addWidget(hotReloadBtn);

        auto* restorePbrBtn = new QPushButton("Restore PBR", this);
        restorePbrBtn->setToolTip("Restore Full Clustered PBR + CSM Shadows");
        connect(restorePbrBtn, &QPushButton::clicked, this, [this]() {
            if (m_onRestorePbr) m_onRestorePbr();
            appendBuildLog("[RHI] Restored full Clustered GGX PBR + CSM shadow pipeline.");
        });
        topRow->addWidget(restorePbrBtn);

        m_compileBtn = new QPushButton("Build (make -j6)", this);
        connect(m_compileBtn, &QPushButton::clicked, this, [this]() { runLiveCompile(); });
        topRow->addWidget(m_compileBtn);
        rootV->addLayout(topRow);

        /* Split Body: File Explorer | Source Editor | Compiler Manager Inspector Tabs */
        auto* spl = new QSplitter(Qt::Horizontal, this);

        m_fileList = new QListWidget(spl);
        m_fileList->setMinimumWidth(210);
        m_fileList->setMaximumWidth(270);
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

        /* Right Compiler Manager Pane */
        m_inspectorTabs = new QTabWidget(codeSplit);

        /* Tab 0: Auto-Reflected Parameters + Live VM Eval Probe */
        auto* paramRoot = new QWidget(m_inspectorTabs);
        auto* paramV = new QVBoxLayout(paramRoot);
        paramV->setContentsMargins(6, 6, 6, 6);
        paramV->setSpacing(6);

        m_compilerStatusLbl = new QLabel("Select a .rmjlang file to compile and inspect.", paramRoot);
        m_compilerStatusLbl->setWordWrap(true);
        m_compilerStatusLbl->setStyleSheet("color: #94a3b8; font-size: 11px;");
        paramV->addWidget(m_compilerStatusLbl);

        auto* probeRow = new QHBoxLayout();
        probeRow->addWidget(new QLabel("Probe X:", paramRoot));
        m_probeX = new QDoubleSpinBox(paramRoot);
        m_probeX->setRange(-10000.0, 10000.0);
        m_probeX->setValue(42.5);
        m_probeX->setSingleStep(1.0);
        connect(m_probeX, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this]() { evalActiveKernel(); });
        probeRow->addWidget(m_probeX);

        probeRow->addWidget(new QLabel("Y:", paramRoot));
        m_probeY = new QDoubleSpinBox(paramRoot);
        m_probeY->setRange(-10000.0, 10000.0);
        m_probeY->setValue(18.0);
        m_probeY->setSingleStep(1.0);
        connect(m_probeY, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this]() { evalActiveKernel(); });
        probeRow->addWidget(m_probeY);
        paramV->addLayout(probeRow);

        m_evalResultLbl = new QLabel("VM Output: (not evaluated)", paramRoot);
        m_evalResultLbl->setWordWrap(true);
        m_evalResultLbl->setStyleSheet("color: #4ade80; font-family: Monospace; font-size: 11px; padding: 4px; background: #0f172a; border-radius: 4px;");
        paramV->addWidget(m_evalResultLbl);

        auto* scroll = new QScrollArea(paramRoot);
        scroll->setWidgetResizable(true);
        m_paramContainer = new QWidget(scroll);
        m_paramForm = new QFormLayout(m_paramContainer);
        m_paramForm->setContentsMargins(4, 4, 4, 4);
        scroll->setWidget(m_paramContainer);
        paramV->addWidget(scroll, 1);
        m_inspectorTabs->addTab(paramRoot, "Parameters & Eval");

        /* Tab 1: Register VM Bytecode / IR */
        m_irView = new QPlainTextEdit(m_inspectorTabs);
        m_irView->setReadOnly(true);
        m_irView->setFont(cf);
        m_irView->setLineWrapMode(QPlainTextEdit::NoWrap);
        m_inspectorTabs->addTab(m_irView, "VM Bytecode");

        /* Tab 2: Emitted GLSL 430 Compute Shader */
        m_glslView = new QPlainTextEdit(m_inspectorTabs);
        m_glslView->setReadOnly(true);
        m_glslView->setFont(cf);
        m_glslView->setLineWrapMode(QPlainTextEdit::NoWrap);
        new CodeSyntaxHighlighter(m_glslView->document());
        m_inspectorTabs->addTab(m_glslView, "GLSL 430 Compute");

        /* Tab 3: Compiler Diagnostics & Build Console */
        m_buildLog = new QPlainTextEdit(m_inspectorTabs);
        m_buildLog->setReadOnly(true);
        m_buildLog->setFont(cf);
        m_buildLog->setPlainText("Ramanuj Compiler & Live Shader Studio Ready.\nOpen scripts/world_terrain.rmjlang and click 'Compile .rmjlang'.");
        m_inspectorTabs->addTab(m_buildLog, "Diagnostics && Build");

        codeSplit->addWidget(m_inspectorTabs);
        codeSplit->setSizes({680, 480});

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
            m_compileBtn->setText("Build (make -j6)");
            appendBuildLog(code == 0 ? "[BUILD SUCCEEDED] Exit code 0" : QString("[BUILD FAILED] Exit code %1").arg(code));
        });

        refreshFileTree();
    }

    ~CodePanel() override {
        if (m_langProg) {
            rmj_lang_program_destroy(m_langProg);
            m_langProg = nullptr;
        }
    }

    void setReloadShadersCallback(std::function<bool()> cb) { m_onReloadShaders = std::move(cb); }
    void setRestorePbrCallback(std::function<void()> cb) { m_onRestorePbr = std::move(cb); }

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
        addGroup("scripts", {"*.rmjlang", "*.hpp", "*.h", "*.cpp"}, QColor(56, 189, 248));
        addGroup("tools/shaders", {"*.comp", "*.frag", "*.vert"}, QColor(192, 132, 252));
        addGroup("shaders", {"*.vert", "*.frag", "*.glsl"}, QColor(192, 132, 252));
        addGroup("include/ramanuj/lang", {"*.h"}, QColor(56, 189, 248));
        addGroup("include/ramanuj/core", {"*.h"}, QColor(56, 189, 248));
        addGroup("include/ramanuj", {"*.h"}, QColor(56, 189, 248));
        addGroup("src/lang", {"*.c", "*.h"}, QColor(74, 222, 128));
        addGroup("src", {"*.c"}, QColor(74, 222, 128));

        if (m_fileList->count() > 0) {
            m_fileList->setCurrentRow(0);
        }
    }

private:
    void clearParamUi() {
        m_paramOverrides.clear();
        while (m_paramForm->rowCount() > 0) {
            m_paramForm->removeRow(0);
        }
    }

    void rebuildParamUi() {
        clearParamUi();
        if (!m_langProg) return;
        u32 pcnt = rmj_lang_program_param_count(m_langProg);
        m_paramOverrides.resize(pcnt);
        for (u32 i = 0; i < pcnt; ++i) {
            const rmj_lang_param_desc* pd = rmj_lang_program_get_param(m_langProg, i);
            rmj_lang_val defVal{};
            defVal.type = pd->type;
            std::memcpy(defVal.f, pd->default_val, sizeof(defVal.f));
            defVal.i[0] = pd->default_i32;
            m_paramOverrides[i] = defVal;

            QString lbl = QString("[%1] %2").arg(QString::fromUtf8(pd->group), QString::fromUtf8(pd->name));
            if (pd->type == RMJ_LANG_F32) {
                auto* sb = new QDoubleSpinBox(m_paramContainer);
                sb->setRange((double)pd->min_val, (double)(pd->max_val > pd->min_val ? pd->max_val : pd->min_val + 100.0f));
                sb->setDecimals(4);
                sb->setSingleStep(std::max(0.001, (double)(pd->max_val - pd->min_val) / 50.0));
                sb->setValue((double)pd->default_val[0]);
                connect(sb, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, i](double v) {
                    if (i < m_paramOverrides.size()) {
                        m_paramOverrides[i] = rmj_lang_f32((f32)v);
                        evalActiveKernel();
                    }
                });
                m_paramForm->addRow(lbl, sb);
            } else if (pd->type == RMJ_LANG_I32) {
                auto* sb = new QSpinBox(m_paramContainer);
                sb->setRange((int)pd->min_val, (int)(pd->max_val > pd->min_val ? pd->max_val : pd->min_val + 32.0f));
                sb->setValue((int)pd->default_i32);
                connect(sb, QOverload<int>::of(&QSpinBox::valueChanged), this, [this, i](int v) {
                    if (i < m_paramOverrides.size()) {
                        m_paramOverrides[i] = rmj_lang_i32((i32)v);
                        evalActiveKernel();
                    }
                });
                m_paramForm->addRow(lbl, sb);
            } else if (pd->type == RMJ_LANG_BOOL) {
                auto* cb = new QCheckBox(m_paramContainer);
                cb->setChecked(pd->default_i32 != 0);
                connect(cb, &QCheckBox::toggled, this, [this, i](bool ch) {
                    if (i < m_paramOverrides.size()) {
                        m_paramOverrides[i] = (rmj_lang_val){RMJ_LANG_BOOL, {ch ? 1.0f : 0.0f, 0, 0, 0}, {ch ? 1 : 0, 0, 0, 0}};
                        evalActiveKernel();
                    }
                });
                m_paramForm->addRow(lbl, cb);
            }
        }
    }

    void evalActiveKernel() {
        if (!m_langProg) return;
        u32 kcnt = rmj_lang_program_kernel_count(m_langProg);
        const char* kname = nullptr;
        u32 kargCnt = 0U;
        rmj_lang_type karg0 = RMJ_LANG_VOID;
        for (u32 i = 0; i < kcnt; ++i) {
            if (rmj_lang_program_kernel_is_gpu(m_langProg, i)) {
                kname = rmj_lang_program_kernel_name(m_langProg, i);
                kargCnt = rmj_lang_program_kernel_arg_count(m_langProg, i);
                if (kargCnt > 0U) karg0 = rmj_lang_program_kernel_arg_type(m_langProg, i, 0U);
                break;
            }
        }
        if (!kname && kcnt > 0U) {
            kname = rmj_lang_program_kernel_name(m_langProg, 0U);
            kargCnt = rmj_lang_program_kernel_arg_count(m_langProg, 0U);
            if (kargCnt > 0U) karg0 = rmj_lang_program_kernel_arg_type(m_langProg, 0U, 0U);
        }
        if (!kname) {
            m_evalResultLbl->setText("No runnable kernel/fn in module.");
            return;
        }

        rmj_lang_val args[2]{};
        u32 acnt = 0U;
        if (kargCnt == 1U && karg0 == RMJ_LANG_VEC2) {
            args[0] = rmj_lang_vec2((f32)m_probeX->value(), (f32)m_probeY->value());
            acnt = 1U;
        } else if (kargCnt == 1U && karg0 == RMJ_LANG_VEC3) {
            args[0] = rmj_lang_vec3((f32)m_probeX->value(), (f32)m_probeY->value(), 0.0f);
            acnt = 1U;
        } else if (kargCnt == 2U && karg0 == RMJ_LANG_F32) {
            args[0] = rmj_lang_f32((f32)m_probeX->value());
            args[1] = rmj_lang_f32((f32)m_probeY->value());
            acnt = 2U;
        } else if (kargCnt == 0U) {
            acnt = 0U;
        } else {
            m_evalResultLbl->setText(QString("Kernel '%1' ready (%2 args)").arg(QString::fromUtf8(kname)).arg(kargCnt));
            return;
        }

        QElapsedTimer timer;
        timer.start();
        rmj_lang_val ret{};
        bool ok = rmj_lang_vm_eval_kernel(
            m_langProg, kname, args, acnt,
            m_paramOverrides.empty() ? nullptr : m_paramOverrides.data(), &ret
        );
        qint64 ns = timer.nsecsElapsed();
        if (!ok) {
            m_evalResultLbl->setStyleSheet("color: #f87171; font-family: Monospace; font-size: 11px; padding: 4px; background: #0f172a; border-radius: 4px;");
            m_evalResultLbl->setText(QString("VM eval error executing '%1'").arg(QString::fromUtf8(kname)));
            return;
        }
        m_evalResultLbl->setStyleSheet("color: #4ade80; font-family: Monospace; font-size: 11px; padding: 4px; background: #0f172a; border-radius: 4px;");
        if (ret.type == RMJ_LANG_DUAL3) {
            m_evalResultLbl->setText(
                QString("%1(%2, %3) => val=%4  grad=(%5, %6)  [%7 us]")
                    .arg(QString::fromUtf8(kname))
                    .arg(m_probeX->value(), 0, 'f', 1).arg(m_probeY->value(), 0, 'f', 1)
                    .arg(ret.f[0], 0, 'f', 4).arg(ret.f[1], 0, 'f', 5).arg(ret.f[2], 0, 'f', 5)
                    .arg((double)ns / 1000.0, 0, 'f', 1));
        } else {
            m_evalResultLbl->setText(
                QString("%1 => (%2, %3, %4, %5) [%6 us]")
                    .arg(QString::fromUtf8(kname))
                    .arg(ret.f[0], 0, 'f', 4).arg(ret.f[1], 0, 'f', 4)
                    .arg(ret.f[2], 0, 'f', 4).arg(ret.f[3], 0, 'f', 4)
                    .arg((double)ns / 1000.0, 0, 'f', 1));
        }
    }

    void compileActiveLang(bool saveFirst) {
        if (saveFirst && !m_activePath.isEmpty()) saveCurrentFile();
        QByteArray srcUtf8 = m_editor->toPlainText().toUtf8();
        QByteArray nameUtf8 = (m_activePath.isEmpty() ? QString("inline.rmjlang") : m_activePath).toUtf8();

        if (m_langProg) {
            rmj_lang_program_destroy(m_langProg);
            m_langProg = nullptr;
        }
        rmj_lang_diag diags[16]{};
        u32 dcnt = 0U;
        QElapsedTimer ct;
        ct.start();
        m_langProg = rmj_lang_compile(srcUtf8.constData(), nameUtf8.constData(), diags, 16U, &dcnt);
        double ms = (double)ct.nsecsElapsed() / 1e6;

        if (!m_langProg) {
            clearParamUi();
            m_irView->clear();
            m_glslView->clear();
            m_compilerStatusLbl->setStyleSheet("color: #f87171; font-size: 11px;");
            m_compilerStatusLbl->setText(QString("Compile FAILED (%1 diagnostic(s))").arg(dcnt));
            for (u32 i = 0; i < dcnt; ++i) {
                appendBuildLog(QString("[RLang %1:%2] %3")
                                   .arg(diags[i].line).arg(diags[i].col)
                                   .arg(QString::fromUtf8(diags[i].message)));
            }
            m_inspectorTabs->setCurrentIndex(3);
            return;
        }

        m_compilerStatusLbl->setStyleSheet("color: #38bdf8; font-size: 11px;");
        m_compilerStatusLbl->setText(QString("Compiled cleanly in %1 ms · %2 params · %3 funcs")
                                         .arg(ms, 0, 'f', 2)
                                         .arg(rmj_lang_program_param_count(m_langProg))
                                         .arg(rmj_lang_program_kernel_count(m_langProg)));

        std::vector<char> buf(65536);
        if (rmj_lang_program_disasm(m_langProg, buf.data(), buf.size())) {
            m_irView->setPlainText(QString::fromUtf8(buf.data()));
        }
        if (rmj_lang_emit_glsl430(m_langProg, nullptr, buf.data(), buf.size())) {
            m_glslView->setPlainText(QString::fromUtf8(buf.data()));
        }

        rebuildParamUi();
        evalActiveKernel();
        appendBuildLog(QString("[RLang] Compiled %1 (%2 ms)").arg(QString::fromUtf8(nameUtf8.constData())).arg(ms, 0, 'f', 2));
    }

    void loadFile(const QString& path) {
        QFile f(path);
        if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) return;
        QTextStream in(&f);
        m_activePath = path;
        m_activePathLbl->setText(path);
        m_editor->setPlainText(in.readAll());
        if (path.endsWith(".rmjlang")) {
            compileActiveLang(false);
        }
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

    void onCreateNewLangScript() {
        bool ok = false;
        QString name = QInputDialog::getText(this, "New RamanujDSL Kernel", "Kernel Name:", QLineEdit::Normal, "custom_biome", &ok);
        name = name.trimmed();
        if (!ok || name.isEmpty()) return;
        static const QRegularExpression validId(QStringLiteral("^[A-Za-z_][A-Za-z0-9_]{0,63}$"));
        if (!validId.match(name).hasMatch()) {
            appendBuildLog(QString("[Error] Invalid identifier '%1'.").arg(name));
            return;
        }
        QDir().mkpath("scripts");
        QString path = QString("scripts/%1.rmjlang").arg(name);
        if (QFile::exists(path)) {
            appendBuildLog(QString("[Error] File already exists: %1").arg(path));
            return;
        }
        QFile f(path);
        if (!f.open(QIODevice::WriteOnly | QIODevice::NewOnly | QIODevice::Text)) return;
        QTextStream out(&f);
        out << "// RamanujDSL Kernel: " << name << "\n"
            << "@param(min=1.0, max=120.0, group=\"Shape\") let amp: f32 = 36.0;\n"
            << "@param(min=0.001, max=0.05, group=\"Shape\") let freq: f32 = 0.01;\n\n"
            << "kernel eval_field(p: vec2) -> dual3 {\n"
            << "    let x: dual3 = dual_x(p.x) * freq;\n"
            << "    let y: dual3 = dual_y(p.y) * freq;\n"
            << "    return fbm2_d(x, y, 4) * amp;\n"
            << "}\n";
        f.close();
        refreshFileTree();
        loadFile(path);
    }

    void onCreateNewScript() {
        bool ok = false;
        QString cls = QInputDialog::getText(this, "New C++ Actor Class", "Actor Class Name:", QLineEdit::Normal, "MyCustomActor", &ok);
        cls = cls.trimmed();
        if (!ok || cls.isEmpty()) return;
        static const QRegularExpression validId(QStringLiteral("^[A-Za-z_][A-Za-z0-9_]{0,63}$"));
        if (!validId.match(cls).hasMatch()) {
            appendBuildLog(QString("[Error] Invalid C++ identifier '%1' (use letters, digits, underscores only).").arg(cls));
            return;
        }
        QDir().mkpath("scripts");
        QString path = QString("scripts/%1.hpp").arg(cls);
        if (QFile::exists(path)) {
            appendBuildLog(QString("[Error] Refusing to overwrite existing file: %1").arg(path));
            return;
        }
        QFile f(path);
        if (!f.open(QIODevice::WriteOnly | QIODevice::NewOnly | QIODevice::Text)) {
            appendBuildLog(QString("[Error] Failed to create %1").arg(path));
            return;
        }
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

    void runLiveCompile() {
        saveCurrentFile();
        if (m_proc->state() != QProcess::NotRunning) return;
        m_compileBtn->setEnabled(false);
        m_compileBtn->setText("Compiling...");
        appendBuildLog("$ make -j6 all");
        m_proc->start("make", {"-j6", "all"});
    }

    void appendBuildLog(const QString& line) {
        if (line.isEmpty()) return;
        m_buildLog->appendPlainText(line);
    }

    QListWidget* m_fileList = nullptr;
    QPlainTextEdit* m_editor = nullptr;
    QTabWidget* m_inspectorTabs = nullptr;
    QLabel* m_compilerStatusLbl = nullptr;
    QLabel* m_evalResultLbl = nullptr;
    QDoubleSpinBox* m_probeX = nullptr;
    QDoubleSpinBox* m_probeY = nullptr;
    QWidget* m_paramContainer = nullptr;
    QFormLayout* m_paramForm = nullptr;
    QPlainTextEdit* m_irView = nullptr;
    QPlainTextEdit* m_glslView = nullptr;
    QPlainTextEdit* m_buildLog = nullptr;
    QLabel* m_activePathLbl = nullptr;
    QPushButton* m_evalLangBtn = nullptr;
    QPushButton* m_compileBtn = nullptr;
    QProcess* m_proc = nullptr;
    QString m_activePath;
    rmj_lang_program* m_langProg = nullptr;
    std::vector<rmj_lang_val> m_paramOverrides;
    std::function<bool()> m_onReloadShaders;
    std::function<void()> m_onRestorePbr;
};

} // namespace rmj_ui
