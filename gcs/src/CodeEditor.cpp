#include "CodeEditor.h"

#include "Paths.h"
#include "Theme.h"

#include <QFile>
#include <QFileInfo>
#include <QFileSystemModel>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeyEvent>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QShortcut>
#include <QSplitter>
#include <QSyntaxHighlighter>
#include <QTextBlock>
#include <QTreeView>
#include <QVBoxLayout>

namespace {

class Highlighter : public QSyntaxHighlighter {
public:
    explicit Highlighter(QTextDocument *doc) : QSyntaxHighlighter(doc) {
        auto fmt = [](const QColor &c, bool bold = false) {
            QTextCharFormat f;
            f.setForeground(c);
            if (bold) f.setFontWeight(QFont::Bold);
            return f;
        };
        const QStringList kw = {"and", "as", "assert", "break", "class", "continue", "def", "del", "elif", "else",
                                "except", "False", "finally", "for", "from", "if", "import", "in", "is", "lambda",
                                "None", "not", "or", "pass", "raise", "return", "True", "try", "while", "with",
                                "yield", "async", "await", "self", "true", "false"};
        for (const QString &k : kw) rules_.append({QRegularExpression(QStringLiteral("\\b%1\\b").arg(k)), fmt(theme::kAcid, true)});
        rules_.append({QRegularExpression(QStringLiteral("\\b[0-9]+(\\.[0-9]+)?\\b")), fmt(QColor(0xE8, 0xA9, 0x3A))});
        rules_.append({QRegularExpression(QStringLiteral("^\\s*\\[\\[?[^\\]]+\\]\\]?")), fmt(QColor(0xE6, 0xEE, 0xF3), true)});  // TOML tables
        rules_.append({QRegularExpression(QStringLiteral("@\\w+")), fmt(QColor(0xE8, 0xA9, 0x3A))});
        rules_.append({QRegularExpression(QStringLiteral("\"[^\"\\n]*\"|'[^'\\n]*'")), fmt(QColor(0xBD, 0xBD, 0xA4))});
        rules_.append({QRegularExpression(QStringLiteral("#[^\\n]*")), fmt(QColor(0x5E, 0x5E, 0x58))});
    }

protected:
    void highlightBlock(const QString &text) override {
        for (const auto &r : rules_) {
            auto it = r.first.globalMatch(text);
            while (it.hasNext()) {
                const auto m = it.next();
                setFormat(int(m.capturedStart()), int(m.capturedLength()), r.second);
            }
        }
    }

private:
    QList<QPair<QRegularExpression, QTextCharFormat>> rules_;
};

class Gutter : public QWidget {
public:
    explicit Gutter(CodeArea *area) : QWidget(area), area_(area) {}
    QSize sizeHint() const override { return {area_->gutterWidth(), 0}; }

protected:
    void paintEvent(QPaintEvent *e) override { area_->paintGutter(e); }

private:
    CodeArea *area_;
};

}  // namespace

CodeArea::CodeArea(QWidget *parent) : QPlainTextEdit(parent), gutter_(new Gutter(this)) {
    setFont(theme::mono(10));
    setLineWrapMode(QPlainTextEdit::NoWrap);
    setTabStopDistance(fontMetrics().horizontalAdvance(QLatin1Char(' ')) * 4);
    connect(this, &QPlainTextEdit::blockCountChanged, this, [this]() { setViewportMargins(gutterWidth(), 0, 0, 0); });
    connect(this, &QPlainTextEdit::updateRequest, this, [this](const QRect &r, int dy) {
        if (dy) gutter_->scroll(0, dy);
        else gutter_->update(0, r.y(), gutter_->width(), r.height());
    });
    setViewportMargins(gutterWidth(), 0, 0, 0);
}

int CodeArea::gutterWidth() const {
    return 14 + fontMetrics().horizontalAdvance(QLatin1Char('9')) * int(QString::number(std::max(1, blockCount())).size());
}

void CodeArea::resizeEvent(QResizeEvent *e) {
    QPlainTextEdit::resizeEvent(e);
    const QRect cr = contentsRect();
    gutter_->setGeometry(QRect(cr.left(), cr.top(), gutterWidth(), cr.height()));
}

void CodeArea::keyPressEvent(QKeyEvent *e) {
    if (e->key() == Qt::Key_Tab) {  // spaces, as Python and the repo's style want
        insertPlainText(QStringLiteral("    "));
        return;
    }
    if (e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) {  // keep indentation
        const QString line = textCursor().block().text();
        const QString indent = line.left(int(line.size() - QString(line).remove(QRegularExpression(QStringLiteral("^\\s+"))).size()));
        QPlainTextEdit::keyPressEvent(e);
        insertPlainText(indent + (line.trimmed().endsWith(QLatin1Char(':')) ? QStringLiteral("    ") : QString()));
        return;
    }
    QPlainTextEdit::keyPressEvent(e);
}

void CodeArea::paintGutter(QPaintEvent *e) {
    QPainter p(gutter_);
    p.fillRect(e->rect(), theme::kHull);
    QTextBlock block = firstVisibleBlock();
    int top = qRound(blockBoundingGeometry(block).translated(contentOffset()).top());
    p.setPen(theme::kDim);
    while (block.isValid() && top <= e->rect().bottom()) {
        if (block.isVisible())
            p.drawText(0, top, gutter_->width() - 6, fontMetrics().height(), Qt::AlignRight, QString::number(block.blockNumber() + 1));
        top += qRound(blockBoundingRect(block).height());
        block = block.next();
    }
}

CodeEditor::CodeEditor(QWidget *parent) : QWidget(parent) {
    model_ = new QFileSystemModel(this);
    model_->setRootPath(paths::repoRoot());
    model_->setNameFilters({QStringLiteral("*.py"), QStringLiteral("*.toml"), QStringLiteral("*.md"), QStringLiteral("*.json"),
                            QStringLiteral("*.cpp"), QStringLiteral("*.h"), QStringLiteral("*.txt"), QStringLiteral("*.sh")});
    model_->setNameFilterDisables(false);
    tree_ = new QTreeView;
    tree_->setModel(model_);
    tree_->setRootIndex(model_->index(paths::repoRoot()));
    for (int c = 1; c < 4; ++c) tree_->hideColumn(c);
    tree_->setMinimumWidth(230);  // beside the code map it must stay readable
    tree_->header()->hide();
    connect(tree_, &QTreeView::activated, this, [this](const QModelIndex &i) {
        if (!model_->isDir(i)) open(model_->filePath(i));
    });

    edit_ = new CodeArea;
    new Highlighter(edit_->document());
    file_ = new QLabel(tr("Double-click a file in the tree."));
    file_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);  // a long path never widens the window
    saveBtn_ = new QPushButton(tr("SAVE"));
    testBtn_ = new QPushButton(tr("TESTS"));
    testBtn_->setToolTip(tr("Run the Python tests"));
    scenarioBtn_ = new QPushButton(tr("SCENARIO"));
    scenarioBtn_->setToolTip(tr("Run this scenario"));
    restartBtn_ = new QPushButton(tr("RESTART"));
    restartBtn_->setToolTip(tr("Restart the backend with this code"));
    scenarioBtn_->setEnabled(false);
    connect(saveBtn_, &QPushButton::clicked, this, &CodeEditor::save);
    connect(testBtn_, &QPushButton::clicked, this, [this]() {
        if (maybeSave()) runTool(tr("pytest"), {QStringLiteral("-m"), QStringLiteral("pytest"), QStringLiteral("-q"), QStringLiteral("-x")});
    });
    connect(scenarioBtn_, &QPushButton::clicked, this, [this]() {
        if (maybeSave()) runTool(tr("scenario"), {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), path_});
    });
    connect(restartBtn_, &QPushButton::clicked, this, [this]() {
        if (maybeSave()) emit restartBackendRequested();
    });
    auto *sc = new QShortcut(QKeySequence::Save, this);
    connect(sc, &QShortcut::activated, this, &CodeEditor::save);

    console_ = new QPlainTextEdit;
    console_->setReadOnly(true);
    console_->setFont(theme::mono(9));
    console_->setMaximumBlockCount(4000);
    proc_.setProcessChannelMode(QProcess::MergedChannels);
    connect(&proc_, &QProcess::readyRead, this, [this]() { console_->appendPlainText(QString::fromUtf8(proc_.readAll()).trimmed()); });
    connect(&proc_, &QProcess::finished, this, [this](int code, QProcess::ExitStatus) {
        console_->appendPlainText(code == 0 ? tr("✔ finished (exit 0)") : tr("✘ failed (exit %1)").arg(code));
        testBtn_->setEnabled(true);
        scenarioBtn_->setEnabled(path_.endsWith(QStringLiteral(".toml")));
    });

    auto *bar = new QHBoxLayout;
    bar->addWidget(file_, 1);
    bar->addWidget(saveBtn_);
    bar->addWidget(testBtn_);
    bar->addWidget(scenarioBtn_);
    bar->addWidget(restartBtn_);
    auto *right = new QWidget;
    auto *rl = new QVBoxLayout(right);
    rl->setContentsMargins(0, 0, 0, 0);
    rl->addLayout(bar);
    auto *vsplit = new QSplitter(Qt::Vertical);
    vsplit->addWidget(edit_);
    vsplit->addWidget(console_);
    vsplit->setStretchFactor(0, 3);
    vsplit->setStretchFactor(1, 1);
    rl->addWidget(vsplit);
    auto *split = new QSplitter;
    split->addWidget(tree_);
    split->addWidget(right);
    split->setStretchFactor(1, 4);
    auto *lay = new QVBoxLayout(this);
    lay->addWidget(split);
}

void CodeEditor::showFolder(const QString &dir) {
    tree_->setRootIndex(model_->index(dir));
    tree_->expandToDepth(0);
}

void CodeEditor::open(const QString &path) {
    if (!maybeSave()) return;
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return;
    edit_->setPlainText(QString::fromUtf8(f.readAll()));
    edit_->document()->setModified(false);
    path_ = path;
    file_->setText(QDir(paths::repoRoot()).relativeFilePath(path));
    scenarioBtn_->setEnabled(path.endsWith(QStringLiteral(".toml")) && path.contains(QStringLiteral("/scenarios/")));
}

bool CodeEditor::save() {
    if (path_.isEmpty()) return true;
    QSaveFile f(path_);  // atomic: never leaves a half-written source file
    if (!f.open(QIODevice::WriteOnly) || f.write(edit_->toPlainText().toUtf8()) < 0 || !f.commit()) {
        QMessageBox::warning(this, tr("Save"), tr("Could not save %1").arg(path_));
        return false;
    }
    edit_->document()->setModified(false);
    console_->appendPlainText(tr("saved %1").arg(QDir(paths::repoRoot()).relativeFilePath(path_)));
    return true;
}

bool CodeEditor::maybeSave() {
    if (!edit_->document()->isModified()) return true;
    const auto b = QMessageBox::question(this, tr("Unsaved changes"), tr("Save changes to %1?").arg(file_->text()),
                                         QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel);
    if (b == QMessageBox::Cancel) return false;
    return b == QMessageBox::Discard || save();
}

void CodeEditor::runTool(const QString &title, const QStringList &args) {
    if (proc_.state() != QProcess::NotRunning) return;
    console_->appendPlainText(QStringLiteral("── %1 ──").arg(title));
    testBtn_->setEnabled(false);
    scenarioBtn_->setEnabled(false);
    proc_.setWorkingDirectory(paths::repoRoot());
    proc_.start(paths::python(), args);
}
