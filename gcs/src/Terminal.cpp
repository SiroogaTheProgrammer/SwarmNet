#include "Terminal.h"

#include "Theme.h"

#include <QGraphicsDropShadowEffect>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPainter>
#include <QPushButton>
#include <QRadialGradient>
#include <QScrollArea>
#include <QScrollBar>
#include <QSettings>
#include <QStyle>
#include <QTimer>
#include <QVBoxLayout>
#include <cmath>
#include <cstdio>

using namespace theme;

namespace {
constexpr int kMaxBlocks = 300;

QColor alpha(QColor c, int a) {
    c.setAlpha(a);
    return c;
}

// CRT: scanlines, a vignette and a slow refresh band, over the scrollback (mouse passes through)
class CrtOverlay : public QWidget {
public:
    explicit CrtOverlay(QWidget *parent) : QWidget(parent) {
        setAttribute(Qt::WA_TransparentForMouseEvents);
        setAttribute(Qt::WA_TranslucentBackground);
        auto *t = new QTimer(this);
        connect(t, &QTimer::timeout, this, [this]() {
            band_ = std::fmod(band_ + 0.004, 1.3);
            update();
        });
        t->start(60);
    }

protected:
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.setPen(QPen(QColor(0, 0, 0, 70), 1));
        for (int y = 0; y < height(); y += 3) p.drawLine(0, y, width(), y);
        const double by = (band_ - 0.15) * height();  // a faint bright band rolling down, like an old tube
        QLinearGradient g(0, by - 60, 0, by + 60);
        g.setColorAt(0, QColor(0, 153, 51, 0));
        g.setColorAt(0.5, QColor(0, 153, 51, 12));
        g.setColorAt(1, QColor(0, 153, 51, 0));
        p.fillRect(QRectF(0, by - 60, width(), 120), g);
        QRadialGradient v(QPointF(rect().center()), std::max(width(), height()) * 0.75);
        v.setColorAt(0.6, QColor(0, 0, 0, 0));
        v.setColorAt(1.0, QColor(0, 0, 0, 150));
        p.fillRect(rect(), v);
    }

private:
    double band_ = 0;
};

// A text block that types itself out (effects on), then shows its full colours.
class TextBlock : public QLabel {
public:
    TextBlock(const QString &html, const QString &plain, const QColor &color, bool animate) : html_(html), plain_(plain), color_(color) {
        setTextFormat(Qt::RichText);
        setWordWrap(true);
        setTextInteractionFlags(Qt::TextSelectableByMouse);
        setFont(mono(10.5));
        if (!animate || plain_.size() < 4) {
            setText(html_);
            return;
        }
        auto *t = new QTimer(this);
        const qsizetype per = std::max<qsizetype>(1, plain_.size() / 12);  // about 200 ms whatever the length
        connect(t, &QTimer::timeout, this, [this, t, per]() {
            shown_ = std::min(plain_.size(), shown_ + per);
            if (shown_ >= plain_.size()) {
                t->stop();
                t->deleteLater();
                setText(html_);
                return;
            }
            setText(QStringLiteral("<span style='color:%1;white-space:pre-wrap'>%2█</span>")
                        .arg(color_.name(), plain_.left(shown_).toHtmlEscaped().replace(QLatin1Char('\n'), QStringLiteral("<br>"))));
        });
        t->start(16);
    }

private:
    QString html_, plain_;
    QColor color_;
    qsizetype shown_ = 0;
};

QString lineHtml(const QString &text, const QColor &color) {
    return QStringLiteral("<span style='color:%1;white-space:pre-wrap'>%2</span>")
        .arg(color.name(), text.toHtmlEscaped().replace(QLatin1Char('\n'), QStringLiteral("<br>")));
}
}  // namespace

// ================================================================ console
Terminal::Terminal(QWidget *parent) : QWidget(parent) {
    setObjectName(QStringLiteral("terminal"));
    fx_ = QSettings().value(QStringLiteral("terminal/fx"), true).toBool();
    auto *head = new QWidget;
    head->setObjectName(QStringLiteral("terminalHead"));
    auto *hl = new QHBoxLayout(head);
    hl->setContentsMargins(10, 3, 8, 3);
    hl->setSpacing(6);
    auto *title = new QLabel(tr("SWARMNET://CONSOLE"));
    title->setFont(mono(10, 500));
    title->setStyleSheet(QStringLiteral("color: %1;").arg(kAcid.name()));
    manualBtn_ = new QPushButton(tr("MANUAL"));
    agentBtn_ = new QPushButton(tr("AGENT"));
    guiBtn_ = new QPushButton(tr("▤ GUI"));
    for (QPushButton *b : {manualBtn_, agentBtn_, guiBtn_}) {
        b->setObjectName(QStringLiteral("segment"));
        b->setFocusPolicy(Qt::NoFocus);
    }
    manualBtn_->setCheckable(true);
    agentBtn_->setCheckable(true);
    manualBtn_->setChecked(true);
    manualBtn_->setToolTip(tr("Typed commands only (help lists them)"));
    agentBtn_->setToolTip(tr("Plain text goes to a local language model that uses the commands as tools; /command still runs a command"));
    guiBtn_->setToolTip(tr("Switch to the plain GUI (F2)"));
    connect(manualBtn_, &QPushButton::clicked, this, [this]() {
        setAgentMode(false);
        emit agentModeChanged(false);
    });
    connect(agentBtn_, &QPushButton::clicked, this, [this]() {
        setAgentMode(true);
        emit agentModeChanged(true);
    });
    connect(guiBtn_, &QPushButton::clicked, this, &Terminal::guiRequested);
    agentLabel_ = new QLabel;
    agentLabel_->setObjectName(QStringLiteral("dim"));
    agentLabel_->setFont(mono(9.5));
    modelState_ = new QLabel;
    modelState_->setFont(mono(9.5));
    stopModelBtn_ = new QPushButton(tr("■ STOP MODEL"));
    stopModelBtn_->setObjectName(QStringLiteral("segment"));
    stopModelBtn_->setFocusPolicy(Qt::NoFocus);
    stopModelBtn_->setToolTip(tr("Shut the local model server down (or unload the model) to free memory"));
    stopModelBtn_->hide();
    connect(stopModelBtn_, &QPushButton::clicked, this, &Terminal::stopModelRequested);
    busy_ = new QLabel;
    busy_->setFont(mono(9.5));
    busy_->setStyleSheet(QStringLiteral("color: %1;").arg(kWarn.name()));
    event_ = new QLabel;
    event_->setFont(mono(9.5));
    event_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);  // long events never widen the window
    event_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    clock_ = new DotLabel(2.0, kAcid);
    clock_->setText(QStringLiteral("T+00:00:00"));
    collapseBtn_ = new QPushButton(QStringLiteral("▾"));
    collapseBtn_->setObjectName(QStringLiteral("segment"));
    collapseBtn_->setFocusPolicy(Qt::NoFocus);
    collapseBtn_->setToolTip(tr("Fold the console (F12)"));
    connect(collapseBtn_, &QPushButton::clicked, this, [this]() { setCollapsed(!collapsed_); });
    hl->addWidget(title);
    hl->addSpacing(8);
    hl->addWidget(manualBtn_);
    hl->addWidget(agentBtn_);
    hl->addWidget(agentLabel_);
    hl->addWidget(modelState_);
    hl->addWidget(stopModelBtn_);
    hl->addWidget(busy_);
    hl->addWidget(event_, 1);
    hl->addSpacing(8);
    hl->addWidget(clock_);
    hl->addWidget(guiBtn_);
    hl->addWidget(collapseBtn_);

    page_ = new QWidget;
    page_->setObjectName(QStringLiteral("terminalPage"));
    blocks_ = new QVBoxLayout(page_);
    blocks_->setContentsMargins(14, 8, 14, 8);
    blocks_->setSpacing(4);
    blocks_->addStretch(1);  // blocks gather at the bottom, like a terminal
    scroll_ = new QScrollArea;
    scroll_->setObjectName(QStringLiteral("terminalScroll"));
    scroll_->setWidget(page_);
    scroll_->setWidgetResizable(true);
    scroll_->setFrameShape(QFrame::NoFrame);
    scroll_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    connect(scroll_->verticalScrollBar(), &QScrollBar::valueChanged, this, [this](int v) {
        follow_ = v >= scroll_->verticalScrollBar()->maximum() - 4;  // scrolled up: stop following
    });
    connect(scroll_->verticalScrollBar(), &QScrollBar::rangeChanged, this, [this]() {
        if (follow_) scroll_->verticalScrollBar()->setValue(scroll_->verticalScrollBar()->maximum());
    });

    prompt_ = new QLabel;
    prompt_->setFont(mono(11, 500));
    in_ = new QLineEdit;
    in_->setObjectName(QStringLiteral("terminalIn"));
    in_->setFont(mono(11));
    in_->installEventFilter(this);
    connect(in_, &QLineEdit::returnPressed, this, &Terminal::submit);
    auto *row = row_ = new QWidget;
    row->setObjectName(QStringLiteral("terminalRow"));
    auto *rl = new QHBoxLayout(row);
    rl->setContentsMargins(14, 4, 14, 6);
    rl->setSpacing(8);
    rl->addWidget(prompt_);
    rl->addWidget(in_, 1);
    body_ = new QWidget;
    auto *bl = new QVBoxLayout(body_);
    bl->setContentsMargins(0, 0, 0, 0);
    bl->setSpacing(0);
    bl->addWidget(scroll_, 1);
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(0);
    lay->addWidget(head);
    lay->addWidget(body_, 1);
    lay->addWidget(row);
    overlay_ = new CrtOverlay(this);
    overlay_->setVisible(fx_);
    palette_ = new QListWidget(this);  // "/" shows every command; filters as you type
    palette_->setObjectName(QStringLiteral("palette"));
    palette_->setFocusPolicy(Qt::NoFocus);
    palette_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    palette_->hide();
    connect(palette_, &QListWidget::itemClicked, this, [this](QListWidgetItem *it) {
        palette_->setCurrentItem(it);
        completeFromPalette();
        in_->setFocus();
    });
    connect(in_, &QLineEdit::textChanged, this, &Terminal::updatePalette);
    history_ = QSettings().value(QStringLiteral("terminal/history")).toStringList();
    historyPos_ = int(history_.size());
    setAgentMode(false);
    setFullScreen(false);
    setMinimumHeight(70);
}

void Terminal::resizeEvent(QResizeEvent *e) {
    QWidget::resizeEvent(e);
    overlay_->setGeometry(rect());
    overlay_->raise();
    placePalette();
}

void Terminal::updatePalette() {
    const QString text = in_->text();
    if (!text.startsWith(QLatin1Char('/')) || confirm_) {
        palette_->hide();
        return;
    }
    const QString typed = text.mid(1);
    QList<Command> hits;
    for (const Command &c : commands_)
        if (c.name.startsWith(typed, Qt::CaseInsensitive)) hits << c;
    paletteHints_ = hits.isEmpty();
    if (paletteHints_)  // typing the arguments: show what this command expects
        for (const Command &c : commands_)
            if (typed.startsWith(c.name + QLatin1Char(' '), Qt::CaseInsensitive)) hits << c;
    palette_->clear();
    if (hits.isEmpty()) {
        palette_->hide();
        return;
    }
    for (const Command &c : hits) {
        auto *it = new QListWidgetItem(palette_);
        it->setData(Qt::UserRole, c.name);
        auto *l = new QLabel(QStringLiteral("<span style='color:%1'>/%2</span> <span style='color:%3'>%4</span>&nbsp;&nbsp;<span style='color:%5'>%6</span>")
                                 .arg(kAcid.name(), c.name.toHtmlEscaped(), kBone.name(), c.args.toHtmlEscaped(), kDim.name(), c.help.toHtmlEscaped()));
        l->setFont(mono(10.5));
        l->setContentsMargins(8, 0, 8, 0);
        it->setSizeHint(QSize(10, 26));
        palette_->setItemWidget(it, l);
    }
    palette_->setCurrentRow(0);
    placePalette();
    palette_->show();
    palette_->raise();
}

void Terminal::placePalette() {
    if (!palette_) return;
    const int rows = std::min(int(palette_->count()), 14);
    const int h = rows * 26 + 6;
    const int w = std::min(width() - 28, 860);
    palette_->setGeometry(14, row_->geometry().top() - h - 2, w, h);
}

bool Terminal::completeFromPalette() {
    QListWidgetItem *it = palette_->currentItem();
    if (!palette_->isVisible() || !it || paletteHints_) return false;
    in_->setText(QLatin1Char('/') + it->data(Qt::UserRole).toString() + QLatin1Char(' '));
    return true;
}

void Terminal::append(QWidget *block) {
    blocks_->addWidget(block);
    while (blocks_->count() - 1 > kMaxBlocks) {  // the stretch is item 0
        QLayoutItem *it = blocks_->takeAt(1);
        delete it->widget();
        delete it;
    }
    if (fx_) {  // phosphor glow on what just arrived; older blocks drop it (each costs a repaint)
        auto *glow = new QGraphicsDropShadowEffect(block);
        glow->setOffset(0, 0);
        glow->setBlurRadius(9);
        glow->setColor(alpha(kAcid, 110));
        block->setGraphicsEffect(glow);
        const int n = blocks_->count();
        if (n > 26)
            if (QWidget *old = blocks_->itemAt(n - 26)->widget()) old->setGraphicsEffect(nullptr);
    }
    overlay_->raise();
    scrollToEnd();
}

void Terminal::scrollToEnd() {
    follow_ = true;
    QTimer::singleShot(0, this, [this]() { scroll_->verticalScrollBar()->setValue(scroll_->verticalScrollBar()->maximum()); });
}

void Terminal::print(const QString &text, const QColor &color) {
    static const bool echoStderr = qEnvironmentVariableIsSet("SWARMNET_TERMINAL_ECHO");  // scripting and tests
    if (echoStderr) fprintf(stderr, "%s\n", qPrintable(text));
    append(new TextBlock(lineHtml(text, color), text, color, fx_ && text.size() < 4000));
}

void Terminal::print(const QString &text) { print(text, kBone); }

void Terminal::printHtml(const QString &html) { append(new TextBlock(html, QString(), kBone, false)); }

void Terminal::echo(const QString &line, bool agent) {
    if (qEnvironmentVariableIsSet("SWARMNET_TERMINAL_ECHO")) fprintf(stderr, "%s %s\n", agent ? "you >" : ">", qPrintable(line));
    auto *l = new TextBlock(QStringLiteral("<span style='color:%1'>%2</span>&nbsp;<span style='color:%3'>%4</span>")
                                .arg(kAcid.name(), agent ? QStringLiteral("you ›") : QStringLiteral("›"), kBone.name(), line.toHtmlEscaped()),
                            QString(), kBone, false);
    l->setContentsMargins(0, 8, 0, 0);
    append(l);
}

QWidget *Terminal::reserve() {
    auto *slot = new QWidget;
    auto *l = new QVBoxLayout(slot);
    l->setContentsMargins(0, 0, 0, 0);
    auto *wait = new QLabel(QStringLiteral("  …"));
    wait->setObjectName(QStringLiteral("dim"));
    l->addWidget(wait);
    blocks_->addWidget(slot);
    scrollToEnd();
    return slot;
}

QWidget *Terminal::addBlock(QWidget *content, const QString &title, QWidget *slot) {
    auto *frame = new QFrame;
    frame->setObjectName(QStringLiteral("consoleBlock"));
    auto *fl = new QVBoxLayout(frame);
    fl->setContentsMargins(1, 1, 1, 1);
    fl->setSpacing(0);
    if (!title.isEmpty()) {
        auto *t = new QLabel(QStringLiteral("┌─ ") + title.toUpper());
        t->setObjectName(QStringLiteral("consoleBlockTitle"));
        t->setFont(mono(9.5, 500));
        fl->addWidget(t);
    }
    fl->addWidget(content);
    if (slot && slot->layout() && blocks_->indexOf(slot) >= 0) {  // fill the reserved place
        while (QLayoutItem *it = slot->layout()->takeAt(0)) {
            delete it->widget();
            delete it;
        }
        slot->layout()->addWidget(frame);
        if (fx_) {
            auto *glow = new QGraphicsDropShadowEffect(frame);
            glow->setOffset(0, 0);
            glow->setBlurRadius(9);
            glow->setColor(alpha(kAcid, 110));
            frame->setGraphicsEffect(glow);
        }
        if (follow_) scrollToEnd();
        return frame;
    }
    append(frame);
    return frame;
}

void Terminal::setModelState(const QString &text, const QColor &color, bool stoppable) {
    modelState_->setText(text);
    modelState_->setStyleSheet(QStringLiteral("color: %1;").arg(color.name()));
    stopModelBtn_->setVisible(stoppable);
}

void Terminal::askConfirm(const QString &what, std::function<void(bool)> answer, const QString &title) {
    confirm_ = std::move(answer);
    auto *box = new QFrame;
    box->setObjectName(QStringLiteral("confirmBlock"));
    auto *bl = new QHBoxLayout(box);
    bl->setContentsMargins(10, 8, 10, 8);
    auto *text = new QLabel(QStringLiteral("<span style='color:%1'>⚠ %2</span>&nbsp;&nbsp;<span style='color:%3'>%4</span>")
                                .arg(kWarn.name(), title.isEmpty() ? tr("THE AGENT WANTS TO RUN") : title, kBone.name(), what.toHtmlEscaped()));
    text->setWordWrap(true);
    text->setFont(mono(11));
    auto *yes = new QPushButton(tr("[Y] RUN"));
    yes->setProperty("kind", "command");
    auto *no = new QPushButton(tr("[N] DECLINE"));
    for (QPushButton *b : {yes, no}) b->setFocusPolicy(Qt::NoFocus);
    connect(yes, &QPushButton::clicked, this, [this]() {
        in_->setText(QStringLiteral("y"));
        submit();
    });
    connect(no, &QPushButton::clicked, this, [this]() {
        in_->setText(QStringLiteral("n"));
        submit();
    });
    bl->addWidget(text, 1);
    bl->addWidget(yes);
    bl->addWidget(no);
    confirmBlock_ = box;
    append(box);
    prompt_->setText(QStringLiteral("y/N ›"));
    prompt_->setStyleSheet(QStringLiteral("color: %1;").arg(kWarn.name()));
    setCollapsed(false);
    focusInput();
}

void Terminal::setAgentMode(bool on) {
    agent_ = on;
    manualBtn_->setChecked(!on);
    agentBtn_->setChecked(on);
    agentLabel_->setVisible(on);
    if (!confirm_) {
        prompt_->setText(on ? QStringLiteral("agent ›") : QStringLiteral("swarmnet ›"));
        prompt_->setStyleSheet(QStringLiteral("color: %1;").arg(kAcid.name()));
    }
    in_->setPlaceholderText(on ? tr("ask the local model · /command runs a command directly")
                               : tr("type a command · help · Tab completes · ↑ history · F2 switches to the GUI"));
}

void Terminal::setAgentLabel(const QString &text) { agentLabel_->setText(text); }
void Terminal::setBusy(const QString &what) { busy_->setText(what.isEmpty() ? QString() : QStringLiteral("● ") + what); }

void Terminal::setEvent(const QString &text, const QColor &color) {
    event_->setText(text);
    event_->setStyleSheet(QStringLiteral("color: %1;").arg(color.name()));
}

void Terminal::clear() {
    while (blocks_->count() > 1) {
        QLayoutItem *it = blocks_->takeAt(1);
        delete it->widget();
        delete it;
    }
}

void Terminal::setClock(const QString &text) { clock_->setText(text); }
void Terminal::focusInput() { in_->setFocus(); }
void Terminal::setInput(const QString &text) {
    in_->setText(text);
    in_->setFocus();
}

void Terminal::setCollapsed(bool c) {
    collapsed_ = c && !full_;
    body_->setVisible(!collapsed_);
    collapseBtn_->setText(collapsed_ ? QStringLiteral("▴") : QStringLiteral("▾"));
}

void Terminal::setFullScreen(bool on) {
    full_ = on;
    guiBtn_->setVisible(on);
    collapseBtn_->setVisible(!on);
    setCollapsed(false);
}

void Terminal::setEffects(bool on) {
    fx_ = on;
    overlay_->setVisible(on);
    QSettings().setValue(QStringLiteral("terminal/fx"), on);
    if (!on)
        for (int i = 1; i < blocks_->count(); ++i)
            if (QWidget *w = blocks_->itemAt(i)->widget()) w->setGraphicsEffect(nullptr);
}

void Terminal::boot(const QList<QPair<QString, QColor>> &lines) {
    auto *banner = new QWidget;
    auto *bl = new QVBoxLayout(banner);
    bl->setContentsMargins(0, 10, 0, 6);
    auto *big = new DotLabel(full_ ? 7.0 : 4.0, kAcid);
    big->setText(QStringLiteral("SWARMNET"));
    auto *sub = new QLabel(tr("GROUND CONTROL · CONSOLE · %1").arg(QStringLiteral(GCS_VERSION)));
    sub->setFont(mono(10));
    sub->setObjectName(QStringLiteral("dim"));
    bl->addWidget(big);
    bl->addWidget(sub);
    append(banner);
    for (int i = 0; i < lines.size(); ++i)  // one line after another, like a boot log
        QTimer::singleShot(fx_ ? 120 * (i + 1) : 0, this, [this, l = lines[i]]() { print(l.first, l.second); });
}

void Terminal::submit() {
    const QString line = in_->text().trimmed();
    in_->clear();
    if (confirm_) {
        auto answer = std::move(confirm_);
        confirm_ = nullptr;
        if (confirmBlock_) confirmBlock_->setEnabled(false);
        setAgentMode(agent_);  // restores the prompt
        const bool yes = line.compare(QStringLiteral("y"), Qt::CaseInsensitive) == 0 || line.compare(QStringLiteral("yes"), Qt::CaseInsensitive) == 0;
        print(yes ? tr("  yes") : tr("  no"), yes ? kAcid : kDim);
        answer(yes);
        return;
    }
    if (line.isEmpty()) return;
    if (history_.isEmpty() || history_.last() != line) history_ << line;
    while (history_.size() > 300) history_.removeFirst();
    historyPos_ = int(history_.size());
    QSettings().setValue(QStringLiteral("terminal/history"), history_);
    emit submitted(line);
}

bool Terminal::eventFilter(QObject *o, QEvent *e) {
    if (o == in_ && e->type() == QEvent::KeyPress) {
        auto *k = static_cast<QKeyEvent *>(e);
        if (palette_->isVisible() && !paletteHints_) {
            if (k->key() == Qt::Key_Up || k->key() == Qt::Key_Down) {
                const int n = palette_->count();
                palette_->setCurrentRow((palette_->currentRow() + (k->key() == Qt::Key_Up ? n - 1 : 1)) % n);
                return true;
            }
            if (k->key() == Qt::Key_Tab) return completeFromPalette();
            if (k->key() == Qt::Key_Return || k->key() == Qt::Key_Enter) {
                // a full command name runs; a partial one completes from the list
                const QString typed = in_->text().mid(1).trimmed();
                bool exact = false;
                for (const Command &c : commands_) exact = exact || c.name.compare(typed, Qt::CaseInsensitive) == 0;
                if (!exact) return completeFromPalette();
            }
            if (k->key() == Qt::Key_Escape) {
                palette_->hide();
                return true;
            }
        }
        if (k->key() == Qt::Key_Up && !history_.isEmpty()) {
            historyPos_ = std::max(0, historyPos_ - 1);
            in_->setText(history_.value(historyPos_));
            return true;
        }
        if (k->key() == Qt::Key_Down) {
            historyPos_ = std::min(int(history_.size()), historyPos_ + 1);
            in_->setText(history_.value(historyPos_));
            return true;
        }
        if (k->key() == Qt::Key_Escape) {
            emit escapePressed();
            return true;
        }
        if (k->key() == Qt::Key_PageUp || k->key() == Qt::Key_PageDown) {
            QScrollBar *sb = scroll_->verticalScrollBar();
            sb->setValue(sb->value() + (k->key() == Qt::Key_PageUp ? -1 : 1) * sb->pageStep());
            return true;
        }
        if (k->key() == Qt::Key_Tab) {  // complete the word under the cursor from the known commands
            const QString text = in_->text();
            const int start = int(text.lastIndexOf(QLatin1Char(' '))) + 1;
            const QString stem = text.mid(start);
            QStringList hits;
            for (const QString &w : words_)
                if (w.startsWith(stem, Qt::CaseInsensitive) && !hits.contains(w)) hits << w;
            if (hits.size() == 1) in_->setText(text.left(start) + hits.first() + QLatin1Char(' '));
            else if (hits.size() > 1) print(hits.join(QStringLiteral("   ")), kDim);
            return true;
        }
    }
    return QWidget::eventFilter(o, e);
}

// ================================================================ run block
RunBlock::RunBlock(const QString &title, QWidget *parent) : QWidget(parent), title_(title) {
    anim_ = new QTimer(this);
    connect(anim_, &QTimer::timeout, this, [this]() {
        ++phase_;
        update();
    });
    anim_->start(70);
    setMinimumHeight(sizeHint().height());
}

QSize RunBlock::sizeHint() const { return {400, done_ ? 150 : 104}; }

void RunBlock::addLine(const QString &line) {
    ++lines_;
    tail_ << line;
    while (tail_.size() > 3) tail_.removeFirst();
    update();
}

void RunBlock::finish(bool ok, const QString &summary) {
    done_ = true;
    ok_ = ok;
    summary_ = summary;
    anim_->stop();
    setMinimumHeight(sizeHint().height());
    updateGeometry();
    update();
}

void RunBlock::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), kPanel);
    p.setFont(mono(10, 500));
    p.setPen(kBone);
    p.drawText(QPointF(12, 22), title_.toUpper() + QStringLiteral("   ") + QString::number(lines_) + tr(" LINES"));
    const QRectF bar(12, 32, width() - 24, 10);
    p.setPen(QPen(kLine, 1));
    p.setBrush(Qt::NoBrush);
    p.drawRect(bar);
    if (!done_) {  // a sweeping block: a terminal spinner made wide
        const double w = bar.width() * 0.18;
        const double x = bar.left() + std::fmod(phase_ * 9.0, bar.width() + w) - w;
        const double x0 = std::max(x, bar.left()), x1 = std::min(x + w, bar.right());
        if (x1 > x0) p.fillRect(QRectF(x0, bar.top() + 1, x1 - x0, bar.height() - 2), alpha(kAcid, 200));
    } else {
        p.fillRect(bar.adjusted(1, 1, -1, -1), ok_ ? alpha(kAcid, 190) : alpha(kSignal, 190));
    }
    p.setFont(mono(9.5));
    p.setPen(kDim);
    for (int i = 0; i < tail_.size(); ++i)
        p.drawText(QRectF(12, 50 + i * 17, width() - 24, 16), Qt::AlignLeft | Qt::AlignVCenter,
                   QFontMetrics(p.font()).elidedText(tail_[i], Qt::ElideRight, width() - 24));
    if (done_) {
        drawDots(p, QPointF(12, 106), ok_ ? QStringLiteral("PASSED") : QStringLiteral("FAILED"), 4.2, ok_ ? kAcid : kSignal);
        p.setFont(mono(10));
        p.setPen(kBone);
        p.drawText(QRectF(dotsWidth(QStringLiteral("PASSED"), 4.2) + 30, 106, width(), 30), Qt::AlignLeft | Qt::AlignVCenter, summary_);
    }
}

// ================================================================ fleet table
FleetTable::FleetTable(QWidget *parent) : QWidget(parent) {}

void FleetTable::setRows(const QList<Row> &rows, const QString &header) {
    rows_ = rows;
    header_ = header;
    setMinimumHeight(sizeHint().height());
    updateGeometry();
    update();
}

QSize FleetTable::sizeHint() const { return {600, 34 + int(rows_.size()) * 24 + 8}; }

void FleetTable::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), kPanel);
    p.setFont(mono(9.5, 500));
    p.setPen(kAcid);
    p.drawText(QPointF(12, 20), header_);
    const int cols[] = {12, 70, 160, 260, 400, 540, 680};  // id, model, state, battery, mode, position, link
    for (int i = 0; i < rows_.size(); ++i) {
        const Row &r = rows_[i];
        const double y = 34 + i * 24;
        if (i % 2) p.fillRect(QRectF(0, y, width(), 24), kPanelRaised);
        const double base = y + 16;
        p.setPen(r.alive ? kBone : kDim);
        p.setFont(mono(10.5, 500));
        p.drawText(QPointF(cols[0], base), QStringLiteral("D%1").arg(r.id));
        p.setFont(mono(10));
        p.setPen(kDim);
        p.drawText(QPointF(cols[1], base), r.model);
        p.setPen(!r.alive || r.level == 2 ? kSignal : r.level == 1 ? kWarn : kAcid);
        p.drawText(QPointF(cols[2], base), r.state);
        for (int k = 0; k < 10; ++k) {  // battery: ten cells, coloured by charge
            const bool on = r.bat * 10 > k + 0.5;
            const QColor c = r.bat < 0.2 ? kSignal : r.bat < 0.4 ? kWarn : kAcid;
            p.fillRect(QRectF(cols[3] + k * 9, y + 7, 7, 10), on ? c : kLine);
        }
        p.setPen(kDim);
        p.drawText(QPointF(cols[3] + 96, base), QStringLiteral("%1%").arg(qRound(r.bat * 100)));
        p.setPen(kBone);
        p.drawText(QPointF(cols[4], base), r.mode + (r.air.isEmpty() ? QString() : QStringLiteral(" · ") + r.air));
        p.setPen(kDim);
        if (width() > cols[5] + 120) p.drawText(QPointF(cols[5], base), QStringLiteral("E%1 N%2").arg(qRound(r.e), 5).arg(qRound(r.n), 5));
        if (width() > cols[6] + 70) {  // link: one pip per radio hop, red when there is none
            if (r.hops < 0) {
                p.setPen(kSignal);
                p.drawText(QPointF(cols[6], base), tr("NO LINK"));
            } else {
                for (int h = 0; h < std::min(r.hops, 6); ++h) p.fillRect(QRectF(cols[6] + h * 10, y + 9, 6, 6), kBone);
            }
        }
    }
}
