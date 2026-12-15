#include "CodeEditor.h"

#include "Paths.h"
#include "Theme.h"

#include <QComboBox>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFrame>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QIcon>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSet>
#include <QShortcut>
#include <QSplitter>
#include <QSyntaxHighlighter>
#include <QTextBlock>
#include <QTextEdit>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>
#include <algorithm>

namespace {

class Highlighter : public QSyntaxHighlighter {
public:
    explicit Highlighter(QTextDocument *doc) : QSyntaxHighlighter(doc) {
        auto fmt = [](const QColor &c, bool bold = false) {
            QTextCharFormat f;
            f.setForeground(c);
            if (bold) f.setFontWeight(QFont::DemiBold);
            return f;
        };
        const QColor kKeyword(0x7C, 0xB2, 0xFF);
        const QColor kString(0x7D, 0xD3, 0xA8);
        const QColor kNumber(0xE8, 0xB8, 0x6B);
        const QColor kComment(0x66, 0x70, 0x84);
        const QStringList kw = {"and", "as", "assert", "break", "class", "continue", "def", "del", "elif", "else",
                                "except", "False", "finally", "for", "from", "if", "import", "in", "is", "lambda",
                                "None", "not", "or", "pass", "raise", "return", "True", "try", "while", "with",
                                "yield", "async", "await", "self", "true", "false", "const", "auto", "void",
                                "bool", "int", "double", "struct", "namespace", "public", "private", "protected"};
        for (const QString &k : kw)
            rules_.append({QRegularExpression(QStringLiteral("\\b%1\\b").arg(k)), fmt(kKeyword, true)});
        rules_.append({QRegularExpression(QStringLiteral("\\b[0-9]+(\\.[0-9]+)?\\b")), fmt(kNumber)});
        rules_.append({QRegularExpression(QStringLiteral("^\\s*\\[\\[?[^\\]]+\\]\\]?")), fmt(theme::kBone, true)});
        rules_.append({QRegularExpression(QStringLiteral("@\\w+")), fmt(kNumber)});
        rules_.append({QRegularExpression(QStringLiteral("\"[^\"\\n]*\"|'[^'\\n]*'")), fmt(kString)});
        rules_.append({QRegularExpression(QStringLiteral("#[^\\n]*|//[^\\n]*")), fmt(kComment)});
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

// Crisp monochrome icons drawn in-memory (avoids QFileSystemModel's background gatherer
// thread, inotify watchers, and OS icon-theme lookups).
QIcon makeTreeIcon(bool folder) {
    QPixmap pm(16, 16);
    pm.fill(Qt::transparent);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing, true);
    if (folder) {
        p.setPen(QPen(QColor(0x9A, 0xA3, 0xB2), 1.35, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(QColor(0x9A, 0xA3, 0xB2, 28));
        QPainterPath path;
        path.moveTo(2.0, 4.2);
        path.lineTo(6.2, 4.2);
        path.lineTo(7.6, 5.8);
        path.lineTo(13.8, 5.8);
        path.lineTo(13.8, 12.6);
        path.lineTo(2.0, 12.6);
        path.closeSubpath();
        p.drawPath(path);
    } else {
        p.setPen(QPen(QColor(0x6E, 0x77, 0x87), 1.25, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(Qt::NoBrush);
        QPainterPath doc;
        doc.moveTo(3.5, 2.2);
        doc.lineTo(9.6, 2.2);
        doc.lineTo(12.5, 5.1);
        doc.lineTo(12.5, 13.8);
        doc.lineTo(3.5, 13.8);
        doc.closeSubpath();
        p.drawPath(doc);
        p.drawLine(QPointF(9.5, 2.4), QPointF(9.5, 5.2));
        p.drawLine(QPointF(9.5, 5.2), QPointF(12.3, 5.2));
    }
    return QIcon(pm);
}

bool populateDir(const QDir &dir, QTreeWidgetItem *parentItem, QTreeWidget *tree,
                 const QString &filter, const QIcon &dirIcon, const QIcon &fileIcon, int depth) {
    if (depth > 8) return false;
    static const QSet<QString> kHidden{
        QStringLiteral("__pycache__"), QStringLiteral("build"), QStringLiteral("build-docker"),
        QStringLiteral("node_modules"), QStringLiteral("out"), QStringLiteral("dist"),
    };
    static const QSet<QString> kExts{
        QStringLiteral("py"), QStringLiteral("toml"), QStringLiteral("md"),
        QStringLiteral("json"), QStringLiteral("cpp"), QStringLiteral("h"),
        QStringLiteral("qss"), QStringLiteral("txt"), QStringLiteral("sh"), QStringLiteral("param"),
    };
    const QFileInfoList entries =
        dir.entryInfoList(QDir::Dirs | QDir::Files | QDir::NoDotAndDotDot,
                          QDir::DirsFirst | QDir::IgnoreCase | QDir::Name);
    bool anyAdded = false;
    for (const QFileInfo &fi : entries) {
        const QString name = fi.fileName();
        if (name.startsWith(QLatin1Char('.')) || kHidden.contains(name)) continue;
        if (fi.isDir()) {
            if (fi.isSymLink()) continue;
            auto *node = new QTreeWidgetItem;
            node->setText(0, name);
            node->setIcon(0, dirIcon);
            node->setData(0, Qt::UserRole, fi.absoluteFilePath());
            node->setData(0, Qt::UserRole + 1, true);
            if (!populateDir(QDir(fi.absoluteFilePath()), node, tree, filter, dirIcon, fileIcon, depth + 1)) {
                delete node;
                continue;
            }
            if (parentItem) parentItem->addChild(node);
            else tree->addTopLevelItem(node);
            if (!filter.isEmpty()) node->setExpanded(true);
            anyAdded = true;
        } else {
            if (!kExts.contains(fi.suffix().toLower())) continue;
            if (!filter.isEmpty() && !name.contains(filter, Qt::CaseInsensitive)) continue;
            auto *leaf = new QTreeWidgetItem;
            leaf->setText(0, name);
            leaf->setIcon(0, fileIcon);
            leaf->setData(0, Qt::UserRole, fi.absoluteFilePath());
            leaf->setData(0, Qt::UserRole + 1, false);
            if (parentItem) parentItem->addChild(leaf);
            else tree->addTopLevelItem(leaf);
            anyAdded = true;
        }
    }
    return anyAdded;
}

}  // namespace

CodeArea::CodeArea(QWidget *parent) : QPlainTextEdit(parent), gutter_(new Gutter(this)) {
    setObjectName(QStringLiteral("codeArea"));
    setFont(theme::mono(10.5));
    setLineWrapMode(QPlainTextEdit::NoWrap);
    setTabStopDistance(fontMetrics().horizontalAdvance(QLatin1Char(' ')) * 4);
    document()->setDocumentMargin(10);
    connect(this, &QPlainTextEdit::blockCountChanged, this, [this]() { setViewportMargins(gutterWidth(), 0, 0, 0); });
    connect(this, &QPlainTextEdit::updateRequest, this, [this](const QRect &r, int dy) {
        if (dy) gutter_->scroll(0, dy);
        else gutter_->update(0, r.y(), gutter_->width(), r.height());
    });
    connect(this, &QPlainTextEdit::cursorPositionChanged, this, &CodeArea::highlightCurrentLine);
    setViewportMargins(gutterWidth(), 0, 0, 0);
    highlightCurrentLine();
}

int CodeArea::gutterWidth() const {
    return 24 + fontMetrics().horizontalAdvance(QLatin1Char('9')) * int(QString::number(std::max(1, blockCount())).size());
}

void CodeArea::resizeEvent(QResizeEvent *e) {
    QPlainTextEdit::resizeEvent(e);
    const QRect cr = contentsRect();
    gutter_->setGeometry(QRect(cr.left(), cr.top(), gutterWidth(), cr.height()));
}

void CodeArea::highlightCurrentLine() {
    QList<QTextEdit::ExtraSelection> extra;
    if (!isReadOnly()) {
        QTextEdit::ExtraSelection sel;
        sel.format.setBackground(QColor(255, 255, 255, 11));
        sel.format.setProperty(QTextFormat::FullWidthSelection, true);
        sel.cursor = textCursor();
        sel.cursor.clearSelection();
        extra.append(sel);
    }
    setExtraSelections(extra);
}

void CodeArea::keyPressEvent(QKeyEvent *e) {
    if (e->key() == Qt::Key_Tab) {
        insertPlainText(QStringLiteral("    "));
        return;
    }
    if (e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) {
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
    p.fillRect(e->rect(), QColor(0x14, 0x17, 0x1D));
    p.setPen(QColor(255, 255, 255, 16));
    p.drawLine(gutter_->width() - 1, e->rect().top(), gutter_->width() - 1, e->rect().bottom());
    QTextBlock block = firstVisibleBlock();
    int top = qRound(blockBoundingGeometry(block).translated(contentOffset()).top());
    const int curBlock = textCursor().blockNumber();
    while (block.isValid() && top <= e->rect().bottom()) {
        if (block.isVisible()) {
            const bool active = block.blockNumber() == curBlock;
            p.setPen(active ? theme::kBone : QColor(0x5E, 0x65, 0x73));
            p.drawText(0, top, gutter_->width() - 10, fontMetrics().height(), Qt::AlignRight,
                       QString::number(block.blockNumber() + 1));
        }
        top += qRound(blockBoundingRect(block).height());
        block = block.next();
    }
}

CodeEditor::CodeEditor(QWidget *parent) : QWidget(parent) {
    // Solid opaque rounded surface so the moving liquid backdrop never shimmers behind code
    auto *surface = new QFrame;
    surface->setObjectName(QStringLiteral("codeSurface"));

    scope_ = new QComboBox;
    struct Scope { QString label, relPath; };
    const QList<Scope> scopes = {
        {tr("Design & aero"), QStringLiteral("src/swarmnet/design")},
        {tr("Generated firmware"), QStringLiteral("out/generated")},
        {tr("Fleet models"), QStringLiteral("fleet")},
        {tr("Onboard core"), QStringLiteral("src/swarmnet/backbone")},
        {tr("Extensions"), QStringLiteral("src/swarmnet/extensions")},
        {tr("Contracts"), QStringLiteral("src/swarmnet/contracts")},
        {tr("Ground station"), QStringLiteral("src/swarmnet/ground")},
        {tr("Simulator"), QStringLiteral("src/swarmnet/sim")},
        {tr("Scenarios"), QStringLiteral("scenarios")},
        {tr("Tests"), QStringLiteral("tests")},
        {tr("Desktop app"), QStringLiteral("gcs/src")},
        {tr("Docs"), QStringLiteral("docs")},
        {tr("All files"), QString()},
    };
    for (const Scope &s : scopes) scope_->addItem(s.label, s.relPath);
    connect(scope_, &QComboBox::currentIndexChanged, this, [this](int) {
        const QString rel = scope_->currentData().toString();
        const QString dir = rel.isEmpty() ? paths::repoRoot() : paths::repoRoot() + QLatin1Char('/') + rel;
        showFolder(dir);
    });

    filter_ = new QLineEdit;
    filter_->setPlaceholderText(tr("Filter files…"));
    filter_->setClearButtonEnabled(true);
    connect(filter_, &QLineEdit::textChanged, this, [this](const QString &) { rebuildTree(); });

    tree_ = new QTreeWidget;
    tree_->setObjectName(QStringLiteral("codeTree"));
    tree_->setColumnCount(1);
    tree_->header()->hide();
    tree_->setIndentation(14);
    tree_->setAnimated(false);
    tree_->setUniformRowHeights(true);
    tree_->setIconSize(QSize(15, 15));
    auto openItem = [this](QTreeWidgetItem *item, int) {
        if (!item || item->data(0, Qt::UserRole + 1).toBool()) return;
        const QString p = item->data(0, Qt::UserRole).toString();
        if (!p.isEmpty()) open(p);
    };
    connect(tree_, &QTreeWidget::itemClicked, this, openItem);
    connect(tree_, &QTreeWidget::itemActivated, this, openItem);

    sidebar_ = new QFrame;
    sidebar_->setObjectName(QStringLiteral("codeSidebar"));
    sidebar_->setMinimumWidth(200);
    auto *sideLay = new QVBoxLayout(sidebar_);
    sideLay->setContentsMargins(12, 12, 12, 12);
    sideLay->setSpacing(8);
    sideLay->addWidget(scope_);
    sideLay->addWidget(filter_);
    sideLay->addWidget(tree_, 1);

    edit_ = new CodeArea;
    new Highlighter(edit_->document());
    connect(edit_->document(), &QTextDocument::modificationChanged, this, [this](bool) { updateHeader(); });

    filesBtn_ = new QPushButton(tr("Files"));
    filesBtn_->setCheckable(true);
    filesBtn_->setChecked(true);
    filesBtn_->setToolTip(tr("Show or hide the file explorer"));
    connect(filesBtn_, &QPushButton::toggled, sidebar_, &QWidget::setVisible);

    file_ = new QLabel(tr("Choose a file on the left to view or edit"));
    file_->setObjectName(QStringLiteral("dim"));
    file_->setFont(theme::ui(10.0, 500));
    file_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);

    saveBtn_ = new QPushButton(tr("Save"));
    saveBtn_->setProperty("kind", "primary");
    saveBtn_->setEnabled(false);
    testBtn_ = new QPushButton(tr("Run tests"));
    testBtn_->setToolTip(tr("Run pytest on the repository"));
    lintBtn_ = new QPushButton(tr("Lint"));
    lintBtn_->setToolTip(tr("Run ruff check across Python sources"));
    scenarioBtn_ = new QPushButton(tr("Run scenario"));
    scenarioBtn_->setToolTip(tr("Run this scenario"));
    scenarioBtn_->setVisible(false);
    restartBtn_ = new QPushButton(tr("Restart"));
    restartBtn_->setToolTip(tr("Restart the backend with this code"));
    outputBtn_ = new QPushButton(tr("Output"));
    outputBtn_->setCheckable(true);
    outputBtn_->setChecked(false);
    outputBtn_->setToolTip(tr("Show or hide tool output"));

    connect(saveBtn_, &QPushButton::clicked, this, &CodeEditor::save);
    connect(testBtn_, &QPushButton::clicked, this, [this]() {
        if (maybeSave()) runTool(tr("pytest"), {QStringLiteral("-m"), QStringLiteral("pytest"), QStringLiteral("-q"), QStringLiteral("-x")});
    });
    connect(lintBtn_, &QPushButton::clicked, this, [this]() {
        if (maybeSave()) runTool(tr("ruff lint"), {QStringLiteral("-m"), QStringLiteral("ruff"), QStringLiteral("check"), QStringLiteral(".")});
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
    console_->setObjectName(QStringLiteral("codeConsole"));
    console_->setReadOnly(true);
    console_->setFont(theme::mono(9.5));
    console_->setMaximumBlockCount(4000);
    console_->setVisible(false);  // hidden until toggled or a tool runs
    connect(outputBtn_, &QPushButton::toggled, console_, &QWidget::setVisible);

    proc_.setProcessChannelMode(QProcess::MergedChannels);
    connect(&proc_, &QProcess::readyRead, this, [this]() { console_->appendPlainText(QString::fromUtf8(proc_.readAll()).trimmed()); });
    connect(&proc_, &QProcess::finished, this, [this](int code, QProcess::ExitStatus) {
        console_->appendPlainText(code == 0 ? tr("✔ finished (exit 0)") : tr("✘ failed (exit %1)").arg(code));
        testBtn_->setEnabled(true);
        lintBtn_->setEnabled(true);
        scenarioBtn_->setEnabled(path_.endsWith(QStringLiteral(".toml")));
    });

    auto *headBar = new QFrame;
    headBar->setObjectName(QStringLiteral("codeBar"));
    auto *bar = new QHBoxLayout(headBar);
    bar->setContentsMargins(12, 8, 12, 8);
    bar->setSpacing(8);
    bar->addWidget(filesBtn_);
    bar->addWidget(file_, 1);
    bar->addWidget(saveBtn_);
    bar->addWidget(testBtn_);
    bar->addWidget(lintBtn_);
    bar->addWidget(scenarioBtn_);
    bar->addWidget(restartBtn_);
    bar->addWidget(outputBtn_);

    auto *vsplit = new QSplitter(Qt::Vertical);
    vsplit->addWidget(edit_);
    vsplit->addWidget(console_);
    vsplit->setStretchFactor(0, 4);
    vsplit->setStretchFactor(1, 1);

    auto *right = new QWidget;
    auto *rl = new QVBoxLayout(right);
    rl->setContentsMargins(0, 0, 0, 0);
    rl->setSpacing(0);
    rl->addWidget(headBar);
    rl->addWidget(vsplit, 1);

    auto *split = new QSplitter;
    split->setHandleWidth(1);
    split->addWidget(sidebar_);
    split->addWidget(right);
    split->setSizes({245, 1180});
    split->setStretchFactor(0, 0);
    split->setStretchFactor(1, 1);

    auto *sLay = new QVBoxLayout(surface);
    sLay->setContentsMargins(0, 0, 0, 0);
    sLay->setSpacing(0);
    sLay->addWidget(split, 1);

    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(surface, 1);

    // Default to Design & aero folder so the tree starts clean and focused
    showFolder(paths::repoRoot() + QStringLiteral("/src/swarmnet/design"));
}

CodeEditor::~CodeEditor() {
    if (proc_.state() != QProcess::NotRunning) {
        proc_.kill();
        proc_.waitForFinished(1000);
    }
}

void CodeEditor::showFolder(const QString &dir) {
    rootDir_ = dir;
    rebuildTree();
}

void CodeEditor::rebuildTree() {
    tree_->setUpdatesEnabled(false);
    tree_->clear();
    if (!rootDir_.isEmpty()) {
        const QIcon dirIcon = makeTreeIcon(true);
        const QIcon fileIcon = makeTreeIcon(false);
        populateDir(QDir(rootDir_), nullptr, tree_, filter_->text().trimmed(), dirIcon, fileIcon, 0);
    }
    tree_->setUpdatesEnabled(true);
}

void CodeEditor::updateHeader() {
    if (path_.isEmpty()) {
        file_->setText(tr("Choose a file on the left to view or edit"));
        saveBtn_->setEnabled(false);
        return;
    }
    const QString rel = QDir(paths::repoRoot()).relativeFilePath(path_).replace(QLatin1Char('/'), QStringLiteral("  /  "));
    const bool mod = edit_->document()->isModified();
    file_->setText(mod ? QStringLiteral("●  ") + rel : rel);
    saveBtn_->setEnabled(mod);
}

void CodeEditor::open(const QString &path) {
    if (path == path_ && edit_->document()->isModified()) return;
    if (path != path_ && !maybeSave()) return;
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return;
    edit_->setPlainText(QString::fromUtf8(f.readAll()));
    edit_->document()->setModified(false);
    path_ = path;
    updateHeader();
    const bool isScen = path.endsWith(QStringLiteral(".toml")) && path.contains(QStringLiteral("/scenarios/"));
    scenarioBtn_->setVisible(isScen);
    scenarioBtn_->setEnabled(isScen);
}

bool CodeEditor::save() {
    if (path_.isEmpty()) return true;
    QSaveFile f(path_);
    if (!f.open(QIODevice::WriteOnly) || f.write(edit_->toPlainText().toUtf8()) < 0 || !f.commit()) {
        QMessageBox::warning(this, tr("Save"), tr("Could not save %1").arg(path_));
        return false;
    }
    edit_->document()->setModified(false);
    updateHeader();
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
    outputBtn_->setChecked(true);
    console_->appendPlainText(QStringLiteral("── %1 ──").arg(title));
    testBtn_->setEnabled(false);
    lintBtn_->setEnabled(false);
    scenarioBtn_->setEnabled(false);
    proc_.setWorkingDirectory(paths::repoRoot());
    proc_.start(paths::python(), args);
}
