#include "Workspace.h"

#include "CodeEditor.h"
#include "LiquidGlass.h"
#include "Paths.h"
#include "Plate.h"
#include "Py.h"
#include "Theme.h"

#include <QComboBox>
#include <QCoreApplication>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileInfo>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QKeyEvent>
#include <QLabel>
#include <QLinearGradient>
#include <QListWidget>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollBar>
#include <QSplitter>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTextBrowser>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

using namespace theme;

namespace {
QLabel *dim(const QString &text) {
    auto *l = new QLabel(text);
    l->setObjectName(QStringLiteral("dim"));
    l->setWordWrap(true);
    return l;
}
QPushButton *cmdButton(const QString &text, const char *kind = "command") {
    auto *b = new QPushButton(text);
    b->setProperty("kind", kind);
    return b;
}

QString friendlyScenarioName(const QString &stem) {
    QStringList parts = stem.split(QLatin1Char('_'), Qt::SkipEmptyParts);
    if (parts.isEmpty()) return stem;
    auto fmtWord = [](const QString &w) {
        const QString low = w.toLower();
        if (low == QStringLiteral("gnss") || low == QStringLiteral("rf") || low == QStringLiteral("uav"))
            return low.toUpper();
        return low.left(1).toUpper() + low.mid(1);
    };
    QString prefix;
    if (parts.first().compare(QStringLiteral("swarm"), Qt::CaseInsensitive) == 0) {
        prefix = QStringLiteral("Swarm");
        parts.removeFirst();
    } else if (parts.first().compare(QStringLiteral("p0"), Qt::CaseInsensitive) == 0) {
        prefix = QStringLiteral("Single");
        parts.removeFirst();
    }
    QStringList tail;
    for (const QString &w : parts) tail << fmtWord(w);
    if (tail.isEmpty()) return prefix;
    const QString rest = tail.join(QLatin1Char(' '));
    return prefix.isEmpty() ? rest : QStringLiteral("%1 · %2").arg(prefix, rest);
}

QString parseScenarioBriefing(const QString &toml) {
    auto match1 = [&](const QString &pat) -> QString {
        const QRegularExpression re(pat, QRegularExpression::MultilineOption);
        const auto m = re.match(toml);
        return m.hasMatch() ? m.captured(1).trimmed() : QString();
    };
    auto countBlocks = [&](const QString &hdr) -> int {
        const QRegularExpression re(QStringLiteral("^\\[\\[%1\\]\\]").arg(hdr), QRegularExpression::MultilineOption);
        int n = 0;
        auto it = re.globalMatch(toml);
        while (it.hasNext()) {
            it.next();
            ++n;
        }
        return n;
    };

    const QString type = match1(QStringLiteral("^type\\s*=\\s*\"([^\"]+)\""));
    const QString dur = match1(QStringLiteral("^duration\\s*=\\s*([0-9.]+)"));
    const QString range = match1(QStringLiteral("^range_m\\s*=\\s*([0-9.]+)"));
    const int nDrones = std::max(1, countBlocks(QStringLiteral("drones")));
    const int nJammers = countBlocks(QStringLiteral("jammers"));
    const int nSpoofers = countBlocks(QStringLiteral("spoofers"));
    const int nIntruders = countBlocks(QStringLiteral("intruders"));
    const int nFailures = countBlocks(QStringLiteral("failures"));

    QStringList exts;
    const QRegularExpression extRe(QStringLiteral("^spec\\s*=\\s*\"([^\"]+)\""), QRegularExpression::MultilineOption);
    auto eit = extRe.globalMatch(toml);
    while (eit.hasNext()) exts << eit.next().captured(1);

    QStringList checks;
    const int ckPos = int(toml.indexOf(QStringLiteral("[checks]")));
    if (ckPos >= 0) {
        const QString tail = toml.mid(ckPos + 8);
        for (const QString &rawLine : tail.split(QLatin1Char('\n'))) {
            const QString line = rawLine.section(QLatin1Char('#'), 0, 0).trimmed();
            if (line.isEmpty()) continue;
            if (line.startsWith(QLatin1Char('['))) break;
            if (line.contains(QLatin1Char('='))) {
                const QString k = line.section(QLatin1Char('='), 0, 0).trimmed().replace(QLatin1Char('_'), QLatin1Char(' '));
                const QString v = line.section(QLatin1Char('='), 1).trimmed();
                checks << QStringLiteral("%1: <b>%2</b>").arg(k.toHtmlEscaped(), v.toHtmlEscaped());
            }
        }
    }

    QStringList pills;
    if (!type.isEmpty()) pills << QStringLiteral("%1 · %2 drone(s)").arg(type == QStringLiteral("swarm") ? QStringLiteral("Swarm") : QStringLiteral("Single")).arg(nDrones);
    if (!dur.isEmpty()) pills << QStringLiteral("Duration %1 s").arg(dur);
    if (!range.isEmpty()) pills << QStringLiteral("Radio %1 m").arg(range);
    if (nJammers > 0) pills << QStringLiteral("%1 jammer(s)").arg(nJammers);
    if (nSpoofers > 0) pills << QStringLiteral("%1 spoofer(s)").arg(nSpoofers);
    if (nIntruders > 0) pills << QStringLiteral("%1 intruder(s)").arg(nIntruders);
    if (nFailures > 0) pills << QStringLiteral("%1 node failure(s)").arg(nFailures);

    QString html = QStringLiteral("<style>body{color:%1;font-size:9.5pt} .dim{color:%2} .tag{color:%3;font-weight:500}</style>")
                       .arg(kBone.name(), kDim.name(), kAcid.name());
    if (!pills.isEmpty()) html += QStringLiteral("<div class='tag'>%1</div>").arg(pills.join(QStringLiteral("  ·  ")).toHtmlEscaped());
    if (!exts.isEmpty())
        html += QStringLiteral("<div class='dim' style='margin-top:4px'>Extensions: %1</div>").arg(exts.join(QStringLiteral(", ")).toHtmlEscaped());
    if (!checks.isEmpty()) {
        html += QStringLiteral("<div class='dim' style='margin-top:8px;font-weight:600'>Acceptance checks (%1)</div>").arg(checks.size());
        html += QStringLiteral("<div style='margin-top:3px;line-height:1.45'>");
        for (const QString &c : checks) html += QStringLiteral("• %1&nbsp;&nbsp;&nbsp;").arg(c);
        html += QStringLiteral("</div>");
    }
    return html;
}
}  // namespace

// ================================================================ home
QList<HomeView::Area> HomeView::areas() {
    return {
        {QStringLiteral("design"), QObject::tr("DESIGN & CAD"), QObject::tr("Airframe geometry, aerodynamics, synthesis, balance and 3D CAD")},
        {QStringLiteral("electronics"), QObject::tr("ELECTRONICS"), QObject::tr("Power tree, FC pinout, 3D harness, dynamic actions, KiCad & BOM")},
        {QStringLiteral("code"), QObject::tr("CODE & TESTS"), QObject::tr("Pin headers, onboard core, extensions, and every test suite")},
        {QStringLiteral("ops"), QObject::tr("OPERATIONS"), QObject::tr("Fly the swarm, simulated or real: launch, live map, tasks, rollout, logs")},
    };
}

HomeView::HomeView(QWidget *parent) : QWidget(parent) {
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setAttribute(Qt::WA_TranslucentBackground);
    status_ = QStringList(kCards, QString());
    live_ = QList<bool>(kCards, false);
    static const char *kArt[kCards] = {
        ":/images/card_design.jpg",
        ":/images/card_electronics.jpg",
        ":/images/card_firmware.jpg",
        ":/images/card_swarm.jpg",
    };
    for (int i = 0; i < kCards; ++i) cardArt_[i] = QPixmap(QString::fromLatin1(kArt[i]));
    animTimer_.setInterval(16);
    connect(&animTimer_, &QTimer::timeout, this, &HomeView::stepAnim);
}

void HomeView::setStatus(int area, const QString &text, bool live) {
    if (area < 0 || area >= status_.size()) return;
    status_[area] = text;
    live_[area] = live;
    update();
}

void HomeView::setFooter(const QString &text) {
    footer_ = text;
    update();
}

QRectF HomeView::tileRect(int i) const {
    const double top = 144, gap = 16, side = 36;
    const double w = (width() - 2 * side - gap) / 2.0;  // two by two
    const double h = std::clamp((height() - top - 62 - gap) / 2.0, 176.0, 290.0);
    return QRectF(side + (i % 2) * (w + gap), top + (i / 2) * (h + gap), w, h);
}

namespace {
constexpr int kGlyph[HomeView::kCards] = {5, 2, 3, 0};  // wing, series, brackets, sweep
// A thin line drawing per area, in a 56 px box: what the area is about, at a glance.
void drawAreaGlyph(QPainter &p, int area, const QRectF &b, const QColor &c, const QColor &accent) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(c, 1.2));
    p.setBrush(Qt::NoBrush);
    const QPointF m = b.center();
    const double r = b.width() / 2;
    switch (area) {
    case 0: {  // operations: a sweep with contacts
        for (double k : {1.0, 0.66, 0.33}) p.drawEllipse(m, r * k, r * k);
        p.drawLine(m, m + QPointF(r * 0.72, -r * 0.7));
        p.setPen(Qt::NoPen);
        p.setBrush(accent);
        p.drawEllipse(m + QPointF(r * 0.42, -r * 0.18), 2.4, 2.4);
        p.drawEllipse(m + QPointF(-r * 0.3, r * 0.5), 2.0, 2.0);
        break;
    }
    case 1: {  // simulator: a flight path through a diamond frame
        QPolygonF d;
        d << QPointF(m.x(), b.top()) << QPointF(b.right(), m.y()) << QPointF(m.x(), b.bottom()) << QPointF(b.left(), m.y());
        p.drawPolygon(d);
        QPainterPath path;
        path.moveTo(b.left() + r * 0.45, m.y() + r * 0.3);
        path.cubicTo(m + QPointF(-r * 0.2, -r * 0.6), m + QPointF(r * 0.2, r * 0.6), QPointF(b.right() - r * 0.45, m.y() - r * 0.3));
        p.setPen(QPen(accent, 1.4, Qt::DashLine));
        p.drawPath(path);
        break;
    }
    case 2: {  // testing: a rising series with plus marks
        p.drawLine(b.bottomLeft(), b.bottomRight());
        p.drawLine(b.bottomLeft(), b.topLeft());
        const QList<QPointF> pts = {{0.1, 0.8}, {0.35, 0.55}, {0.55, 0.62}, {0.8, 0.25}, {0.95, 0.15}};
        QPolygonF line;
        for (const QPointF &q : pts) line << QPointF(b.left() + q.x() * b.width(), b.top() + q.y() * b.height());
        p.setPen(QPen(accent, 1.4));
        p.drawPolyline(line);
        p.setPen(QPen(c, 1));
        for (const QPointF &q : {QPointF(0.25, 0.3), QPointF(0.6, 0.85), QPointF(0.75, 0.6)}) {
            const QPointF k(b.left() + q.x() * b.width(), b.top() + q.y() * b.height());
            p.drawLine(k - QPointF(3, 0), k + QPointF(3, 0));
            p.drawLine(k - QPointF(0, 3), k + QPointF(0, 3));
        }
        break;
    }
    case 3: {  // code: brackets around a cursor
        const double h = r * 0.8;
        p.drawPolyline(QPolygonF{m + QPointF(-r * 0.35, -h), m + QPointF(-r * 0.85, 0), m + QPointF(-r * 0.35, h)});
        p.drawPolyline(QPolygonF{m + QPointF(r * 0.35, -h), m + QPointF(r * 0.85, 0), m + QPointF(r * 0.35, h)});
        p.setPen(QPen(accent, 1.6));
        p.drawLine(m + QPointF(r * 0.15, -h * 0.75), m + QPointF(-r * 0.15, h * 0.75));
        break;
    }
    case 4: {  // field: a quad seen from above
        QPolygonF hub;
        hub << m + QPointF(0, -6) << m + QPointF(6, 0) << m + QPointF(0, 6) << m + QPointF(-6, 0);
        p.drawPolygon(hub);
        for (QPointF d : {QPointF(1, 1), QPointF(1, -1), QPointF(-1, 1), QPointF(-1, -1)}) {
            const QPointF tip = m + d * (r * 0.62);
            p.drawLine(m + d * 5, tip);
            p.setPen(QPen(accent, 1.2));
            p.drawEllipse(tip, r * 0.22, r * 0.22);
            p.setPen(QPen(c, 1.2));
        }
        break;
    }
    default: {  // design: a swept wing planform with its chord line
        QPolygonF wing;
        wing << m + QPointF(-r * 0.08, -r) << m + QPointF(r * 0.08, -r) << m + QPointF(r, r * 0.35) << m + QPointF(r, r * 0.6)
             << m + QPointF(0, r * 0.15) << m + QPointF(-r, r * 0.6) << m + QPointF(-r, r * 0.35);
        p.drawPolygon(wing);
        p.setPen(QPen(accent, 1.2, Qt::DashLine));
        p.drawLine(m + QPointF(-r, r * 0.1), m + QPointF(r, r * 0.1));
        break;
    }
    }
    p.restore();
}
}  // namespace

void HomeView::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.setRenderHint(QPainter::SmoothPixmapTransform);

    drawMark(p, QRectF(38, 34, 52, 52));
    drawDisplay(p, QPointF(108, 38), QStringLiteral("SwarmNet"), 22.0, kBone);
    p.setFont(ui(10.5));
    p.setPen(kDim);
    p.drawText(QPointF(109, 84), tr("Design · Electronics · Code & Tests · Operations. Press 1–4 or click a card."));

    const QList<Area> list = areas();
    for (int i = 0; i < list.size(); ++i) {
        const QRectF r = tileRect(i);
        const double hf = hoverFrac_[i];
        const bool hot = hf > 0.35;
        const QPainterPath shape = panelPath(r.adjusted(0.5, 0.5, -0.5, -0.5), kRadiusPanel);
        paintGlass(p, this, shape, true, hot);

        // Bespoke Nano Banana dark-obsidian studio artwork, aspect-cropped with subtle hover zoom
        if (!cardArt_[i].isNull()) {
            p.save();
            p.setClipPath(shape);
            const QSizeF imgSz = cardArt_[i].size();
            const double scale = std::max(r.width() / imgSz.width(), r.height() / imgSz.height()) * (1.0 + 0.035 * hf);
            const double dw = imgSz.width() * scale;
            const double dh = imgSz.height() * scale;
            const QRectF dst(r.center().x() - dw * 0.5, r.top() + (r.height() * 0.42) - dh * 0.46, dw, dh);
            p.setOpacity(0.84 + 0.14 * hf);
            p.drawPixmap(dst.toRect(), cardArt_[i]);
            p.setOpacity(1.0);

            // Silky bottom-up obsidian scrim so text always reads at crisp contrast
            QLinearGradient scrim(r.topLeft(), r.bottomLeft());
            scrim.setColorAt(0.0, QColor(11, 13, 17, int(45 - 20 * hf)));
            scrim.setColorAt(0.42, QColor(11, 13, 17, int(115 - 20 * hf)));
            scrim.setColorAt(0.70, QColor(11, 13, 17, 218));
            scrim.setColorAt(1.0, QColor(11, 13, 17, 246));
            p.fillPath(shape, scrim);
            p.restore();
        } else {
            const double gs = std::min(56.0, r.height() * 0.3);
            drawAreaGlyph(p, kGlyph[i], QRectF(r.right() - 34 - gs, r.top() + 34, gs, gs), hot ? kBone : alpha(kBone, 80),
                          hot ? kBone : alpha(kBone, 130));
        }

        // Crisp border & subtle pearl hover rim
        p.setPen(QPen(QColor(255, 255, 255, int(24 + 54 * hf)), 1.0));
        p.setBrush(Qt::NoBrush);
        p.drawPath(shape);

        // Top-left frosted step badge ("01" .. "06")
        const QRectF pill(r.left() + 16, r.top() + 14, 34, 24);
        p.setPen(QPen(QColor(255, 255, 255, hot ? 76 : 36), 1.0));
        p.setBrush(QColor(13, 15, 20, 175));
        p.drawPath(panelPath(pill, 8.0));
        p.setFont(mono(9.0, true));
        p.setPen(hot ? Qt::white : kBone);
        p.drawText(pill, Qt::AlignCenter, QStringLiteral("0%1").arg(i + 1));

        // Title, description and status anchored in the clean lower scrim band
        const double cap = std::clamp(r.width() / 20.0, 14.0, 19.0);
        const double titleY = r.bottom() - 96.0;
        drawDisplay(p, QPointF(r.left() + 18, titleY), list[i].title, cap, hot ? Qt::white : kBone);
        p.setFont(ui(9.5));
        p.setPen(hot ? kBone : QColor(0xB4, 0xBC, 0xCA));
        p.drawText(QRectF(r.left() + 18, titleY + cap + 8.0, r.width() - 36, 34), Qt::TextWordWrap, list[i].line);
        if (!status_[i].isEmpty()) {
            const QRectF sr(r.left() + 18, r.bottom() - 28, r.width() - 36, 18);
            p.setPen(Qt::NoPen);
            p.setBrush(live_[i] ? kSuccess : kDim);
            p.drawEllipse(QPointF(sr.left() + 3, sr.center().y()), 3, 3);
            p.setFont(ui(8.8, 500));
            p.setPen(live_[i] ? kSuccess : kDim);
            p.drawText(sr.adjusted(13, 0, 0, 0), Qt::AlignLeft | Qt::AlignVCenter, status_[i]);
        }
    }
    p.setFont(ui(9.5));
    p.setPen(kDim);
    p.drawText(QRectF(38, height() - 38, width() - 76, 20), Qt::AlignLeft | Qt::AlignVCenter, footer_);
}

void HomeView::stepAnim() {
    bool settled = true;
    for (int i = 0; i < kCards; ++i) {
        const double target = (i == hover_) ? 1.0 : 0.0;
        const double d = target - hoverFrac_[i];
        if (std::abs(d) > 0.015) {
            hoverFrac_[i] += d * 0.24;
            settled = false;
        } else {
            hoverFrac_[i] = target;
        }
    }
    if (settled) animTimer_.stop();
    update();
}

void HomeView::leaveEvent(QEvent *) {
    if (hover_ < 0) return;
    hover_ = -1;
    setCursor(Qt::ArrowCursor);
    if (reducedMotion()) {
        for (double &f : hoverFrac_) f = 0.0;
        animTimer_.stop();
        update();
    } else if (!animTimer_.isActive()) {
        animTimer_.start();
    }
}

void HomeView::mouseMoveEvent(QMouseEvent *e) {
    int h = -1;
    for (int i = 0; i < kCards; ++i)
        if (tileRect(i).contains(e->position())) h = i;
    if (h != hover_) {
        hover_ = h;
        setCursor(h >= 0 ? Qt::PointingHandCursor : Qt::ArrowCursor);
        if (reducedMotion()) {
            for (int i = 0; i < kCards; ++i) hoverFrac_[i] = (i == hover_) ? 1.0 : 0.0;
            animTimer_.stop();
            update();
        } else if (!animTimer_.isActive()) {
            animTimer_.start();
        }
    }
}

void HomeView::mousePressEvent(QMouseEvent *e) {
    for (int i = 0; i < kCards; ++i)
        if (tileRect(i).contains(e->position())) emit areaChosen(i);
}

void HomeView::keyPressEvent(QKeyEvent *e) {
    if (e->key() >= Qt::Key_1 && e->key() <= Qt::Key_0 + kCards) emit areaChosen(e->key() - Qt::Key_1);
    else QWidget::keyPressEvent(e);
}

// ================================================================ run panel
RunPanel::RunPanel(QWidget *parent) : QWidget(parent) {
    jobs_ = new QWidget;
    auto *jl = new QHBoxLayout(jobs_);
    jl->setContentsMargins(0, 0, 0, 0);
    jl->setSpacing(8);
    jl->addStretch(1);
    stop_ = new QPushButton(tr("Stop"));
    stop_->setProperty("kind", "danger");
    stop_->setEnabled(false);
    connect(stop_, &QPushButton::clicked, this, [this]() { proc_.kill(); });
    jl->addWidget(stop_);
    status_ = new QLabel(tr("Ready — select a run above to stream live output"));
    status_->setFont(ui(9.5, 500));
    status_->setStyleSheet(QStringLiteral("color: %1;").arg(kDim.name()));
    console_ = new QPlainTextEdit;
    console_->setReadOnly(true);
    console_->setMaximumBlockCount(8000);
    console_->setFont(mono(9.8));
    console_->setPlaceholderText(tr("Run output, check pass/fail metrics, and telemetry logs appear here…"));
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(8);
    lay->addWidget(jobs_);
    lay->addWidget(status_);
    lay->addWidget(console_, 1);
    proc_.setWorkingDirectory(paths::repoRoot());
    proc_.setProcessChannelMode(QProcess::MergedChannels);
    connect(&proc_, &QProcess::readyRead, this, [this]() {
        console_->appendPlainText(QString::fromUtf8(proc_.readAll()).trimmed());
        console_->verticalScrollBar()->setValue(console_->verticalScrollBar()->maximum());
    });
    connect(&proc_, &QProcess::finished, this, [this](int code, QProcess::ExitStatus st) {
        const bool ok = st == QProcess::NormalExit && code == 0;
        const QString secs = QString::number(clock_.elapsed() / 1000.0, 'f', 1);
        status_->setText(ok ? tr("● %1 passed (%2 s)").arg(current_, secs) : tr("● %1 failed (exit %2, %3 s)").arg(current_).arg(code).arg(secs));
        status_->setStyleSheet(QStringLiteral("color: %1;").arg((ok ? kAcid : kSignal).name()));
        stop_->setEnabled(false);
        for (QPushButton *b : jobs_->findChildren<QPushButton *>())
            if (b != stop_) b->setEnabled(true);
        emit finished(current_, ok);
    });
    connect(&proc_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError e) {
        if (e == QProcess::FailedToStart) console_->appendPlainText(tr("cannot start: %1").arg(proc_.program()));
    });
}

QPushButton *RunPanel::addJob(const QString &label, const QString &tip, const QString &program, const QStringList &args) {
    auto *b = cmdButton(label);
    b->setToolTip(tip);
    auto *jl = static_cast<QHBoxLayout *>(jobs_->layout());
    jl->insertWidget(jl->count() - 2, b);
    connect(b, &QPushButton::clicked, this, [this, label, program, args]() { run(label, program, args); });
    return b;
}

void RunPanel::run(const QString &label, const QString &program, const QStringList &args) {
    if (busy()) return;
    const QString prog = program == QStringLiteral("python") ? paths::python() : program;
    current_ = label;
    console_->clear();
    console_->appendPlainText(QStringLiteral("$ %1 %2").arg(QFileInfo(prog).fileName(), args.join(QLatin1Char(' '))));
    status_->setText(tr("▶ %1 running…").arg(label));
    status_->setStyleSheet(QStringLiteral("color: %1;").arg(kWarn.name()));
    for (QPushButton *b : jobs_->findChildren<QPushButton *>()) b->setEnabled(b == stop_);
    clock_.start();
    proc_.start(prog, args);
}

// ================================================================ simulator
SimulatorArea::SimulatorArea(QWidget *parent) : QWidget(parent) {
    list_ = new QListWidget;
    list_->setFont(ui(10.5));
    title_ = new QLabel;
    title_->setFont(ui(14, 600));
    desc_ = dim(QString());
    desc_->setStyleSheet(QStringLiteral("color: %1;").arg(kBone.name()));
    briefing_ = new QTextBrowser;
    briefing_->setFrameShape(QFrame::NoFrame);
    briefing_->viewport()->setAutoFillBackground(false);
    briefing_->setOpenLinks(false);
    briefing_->setMaximumHeight(128);
    briefing_->setFont(ui(9.5));
    speed_ = new QDoubleSpinBox;
    speed_->setRange(0.5, 50);
    speed_->setValue(5);
    speed_->setPrefix(tr("Speed "));
    speed_->setSuffix(QStringLiteral("×"));
    speed_->setToolTip(tr("Simulated seconds per real second"));
    auto *live = cmdButton(tr("Launch"), "primary");
    live->setToolTip(tr("Fly this scenario live, then command it on the map"));
    auto *stop = cmdButton(tr("Stop"), "danger");
    runner_ = new RunPanel;
    auto *check = cmdButton(tr("Run checks"));
    check->setToolTip(tr("Run the scenario headless and evaluate its acceptance checks"));
    auto *record = cmdButton(tr("Record replay"));
    record->setToolTip(tr("Run headless and save a replay to out/<scenario>.json"));
    connect(live, &QPushButton::clicked, this, [this]() { emit startLive(scenario(), speed()); });
    connect(stop, &QPushButton::clicked, this, &SimulatorArea::stopLive);
    connect(check, &QPushButton::clicked, this, [this]() {
        runner_->run(tr("Scenario checks"), QStringLiteral("python"), {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), scenario(), QStringLiteral("-v")});
    });
    connect(record, &QPushButton::clicked, this, [this]() {
        const QString name = QFileInfo(scenario()).completeBaseName();
        runner_->run(tr("Record replay"), QStringLiteral("python"),
                     {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), scenario(), QStringLiteral("--record"), QStringLiteral("out/%1.json").arg(name)});
    });
    runner_->addJob(tr("Run all scenarios"), tr("Run the full single-drone and swarm battery with comparisons"), QStringLiteral("python"),
                    {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), QStringLiteral("scenarios"), QStringLiteral("--compare"), QStringLiteral("-v")});
    connect(list_, &QListWidget::currentRowChanged, this, [this](int) {
        QListWidgetItem *it = list_->currentItem();
        if (!it) return;
        title_->setText(it->text());
        desc_->setText(it->data(Qt::UserRole + 1).toString());
        briefing_->setHtml(it->data(Qt::UserRole + 2).toString());
    });

    auto *scenarios = new Plate(tr("Scenarios"));
    scenarios->body()->addWidget(list_);
    auto *detail = new Plate(tr("Scenario briefing"));
    auto *buttons = new QHBoxLayout;
    buttons->setSpacing(8);
    buttons->addWidget(speed_);
    buttons->addWidget(live);
    buttons->addWidget(stop);
    buttons->addStretch(1);
    buttons->addWidget(check);
    buttons->addWidget(record);
    detail->body()->addWidget(title_);
    detail->body()->addWidget(desc_);
    detail->body()->addWidget(briefing_);
    detail->body()->addLayout(buttons);
    detail->body()->addWidget(runner_, 1);
    auto *split = new QSplitter;
    split->addWidget(scenarios);
    split->addWidget(detail);
    split->setSizes({340, 1040});

    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(split);
    load();
}

void SimulatorArea::load() {
    list_->clear();
    const QDir dir(paths::repoRoot() + QStringLiteral("/scenarios"));
    static const QRegularExpression descRe(QStringLiteral("^description\\s*=\\s*\"(.*)\"\\s*$"), QRegularExpression::MultilineOption);
    QStringList files = dir.entryList({QStringLiteral("*.toml")}, QDir::Files, QDir::Name);
    std::stable_sort(files.begin(), files.end(), [](const QString &a, const QString &b) {  // swarm ones first
        return a.startsWith(QStringLiteral("swarm_")) && !b.startsWith(QStringLiteral("swarm_"));
    });
    int defaultRow = 0;
    for (int i = 0; i < files.size(); ++i) {
        const QString &f = files[i];
        QFile file(dir.filePath(f));
        QString raw, desc;
        if (file.open(QIODevice::ReadOnly)) {
            raw = QString::fromUtf8(file.readAll());
            desc = descRe.match(raw).captured(1);
        }
        const QString stem = f.chopped(5);
        auto *it = new QListWidgetItem(friendlyScenarioName(stem));
        it->setData(Qt::UserRole, QStringLiteral("scenarios/") + f);
        it->setData(Qt::UserRole + 1, desc);
        it->setData(Qt::UserRole + 2, parseScenarioBriefing(raw));
        it->setToolTip(desc);
        list_->addItem(it);
        if (stem == QStringLiteral("swarm_contested")) defaultRow = i;
    }
    if (list_->count() > 0) list_->setCurrentRow(defaultRow);
}

QString SimulatorArea::scenario() const {
    return list_->currentItem() ? list_->currentItem()->data(Qt::UserRole).toString() : QString();
}

double SimulatorArea::speed() const { return speed_->value(); }

// ================================================================ testing
TestingArea::TestingArea(QWidget *parent) : QWidget(parent) {
    runner_ = new RunPanel;
    summary_ = new QLabel(tr("No checks run yet in this session."));
    summary_->setFont(ui(10.0, 500));
    const QString py = QStringLiteral("python");
    runner_->addJob(tr("Python tests"), tr("pytest: unit, architecture, design, electronics and scenario tests"), py, {QStringLiteral("-m"), QStringLiteral("pytest"), QStringLiteral("-q")});
    runner_->addJob(tr("Scenario battery"), tr("Run every scenario and verify all acceptance checks"), py,
                    {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), QStringLiteral("scenarios"), QStringLiteral("--compare")});
    runner_->addJob(tr("Fleet check"), tr("Validate fleet/: models, units, hardware vs extensions"), py,
                    {QStringLiteral("-m"), QStringLiteral("swarmnet.design"), QStringLiteral("check")});
    runner_->addJob(tr("Lint (ruff)"), tr("ruff check across repository"), py, {QStringLiteral("-m"), QStringLiteral("ruff"), QStringLiteral("check"), QStringLiteral(".")});
    const QString appTests = QCoreApplication::applicationDirPath() + QStringLiteral("/gcs_tests");
    QPushButton *app = runner_->addJob(tr("App tests"), tr("Desktop app C++ test suite (gcs_tests)"), appTests, {});
    app->setEnabled(QFileInfo::exists(appTests));
    if (!app->isEnabled()) app->setToolTip(tr("gcs_tests was not built next to this app"));
    connect(runner_, &RunPanel::finished, this, [this](const QString &label, bool ok) {
        results_.insert(label, ok);
        QStringList parts;
        for (auto it = results_.cbegin(); it != results_.cend(); ++it)
            parts << QStringLiteral("%1 %2").arg(it.value() ? QStringLiteral("✔") : QStringLiteral("✖"), it.key());
        parts.sort();
        summary_->setText(parts.join(QStringLiteral("     ")));
    });
    auto *plate = new Plate(tr("Verification suite"));
    plate->body()->addWidget(dim(tr("Run unit tests, scenario verification, fleet validation, lint, and desktop C++ tests.")));
    plate->body()->addWidget(summary_);
    plate->body()->addWidget(runner_, 1);
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(plate);
}

// ================================================================ code map
CodeMapArea::CodeMapArea(CodeEditor *editor, QWidget *parent) : QWidget(parent), editor_(editor) {
    tabs_ = new LiquidTabWidget;
    tabs_->addTab(editor_, tr("EDITOR"));
    tabs_->addTab(new TestingArea, tr("TESTS"));
    theme::sizeToCurrentPage(tabs_->findChild<QStackedWidget *>());
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(tabs_, 1);
}

void CodeMapArea::showTests() { tabs_->setCurrentIndex(1); }

void CodeMapArea::refresh() {}

// ================================================================ launch
LaunchArea::LaunchArea(QWidget *parent) : QWidget(parent) {
    sim_ = new SimulatorArea;
    field_ = new FieldArea;
    stack_ = new QStackedWidget;
    stack_->addWidget(sim_);
    stack_->addWidget(field_);
    theme::sizeToCurrentPage(stack_);
    auto *row = new QHBoxLayout;
    row->setSpacing(6);
    mode_ = new LiquidTabBar;
    mode_->addTab(tr("SIMULATION"));
    mode_->addTab(tr("REAL DRONES"));
    mode_->setTabToolTip(0, tr("The digital twin: the same swarm, ground station and commands, flown in a scenario"));
    mode_->setTabToolTip(1, tr("The same mission on real aircraft over MAVLink, with preflight checks per unit"));
    note_ = dim(QString());
    row->addWidget(mode_);
    row->addSpacing(12);
    row->addWidget(note_, 1);
    connect(mode_, &QTabBar::currentChanged, this, [this](int i) { setReal(i == 1); });
    connect(sim_, &SimulatorArea::startLive, this, &LaunchArea::startLive);
    connect(sim_, &SimulatorArea::stopLive, this, &LaunchArea::stopLive);
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(8);
    lay->addLayout(row);
    lay->addWidget(stack_, 1);
    setReal(false);
}

void LaunchArea::setReal(bool real) {
    stack_->setCurrentIndex(real ? 1 : 0);
    mode_->setCurrentIndex(real ? 1 : 0);
    note_->setText(real ? tr("Pick a unit, run its preflight, connect. The map, tasks and rollout work the same as in simulation.")
                        : tr("Pick a scenario and launch: the map, tasks and rollout are the ones you will use on real drones."));
    if (real) field_->refresh();
}

// ================================================================ field
FieldArea::FieldArea(QWidget *parent) : QWidget(parent) {
    unit_ = new QComboBox;
    connect(unit_, &QComboBox::currentTextChanged, this, &FieldArea::showUnit);
    checklist_ = new QLabel;
    checklist_->setWordWrap(true);
    checklist_->setFont(ui(11));
    checklist_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    checklist_->setTextFormat(Qt::RichText);
    auto *connectBtn = cmdButton(tr("Connect (MAVLink)"));
    connectBtn->setEnabled(false);
    connectBtn->setToolTip(tr("Phase W6: an autopilot-neutral MAVLink link"));

    auto *status = new Plate(tr("Link"));
    status->setStatus(tr("not built yet · phase W6"));
    status->body()->addWidget(dim(tr("This area will fly your real drones: a MAVLink link that works with ArduPilot (recommended for winged and quadplane "
                                     "aircraft) or PX4, telemetry, arming checks from the unit's model, mode changes, mission upload, and logbook "
                                     "entries written by each flight. Until then, the PX4 bridge can be tried against its built-in stand-in below.")));
    auto *runner = new RunPanel;
    runner->addJob(tr("PX4 stand-in flight"), tr("One drone through the MAVLink bridge against the built-in PX4 stand-in"), QStringLiteral("python"),
                   {QStringLiteral("-m"), QStringLiteral("swarmnet.sim.px4_run"), QStringLiteral("--fake"), QStringLiteral("--duration"), QStringLiteral("40")});
    auto *row = new QHBoxLayout;
    row->addWidget(connectBtn);
    row->addStretch(1);
    status->body()->addLayout(row);
    status->body()->addWidget(runner, 1);

    auto *pre = new Plate(tr("Preflight"));
    auto *pick = new QHBoxLayout;
    pick->addWidget(dim(tr("UNIT")));
    pick->addWidget(unit_, 1);
    pre->body()->addLayout(pick);
    pre->body()->addWidget(checklist_, 1);
    pre->setMinimumWidth(260);

    auto *split = new QSplitter;
    split->addWidget(pre);
    split->addWidget(status);
    split->setSizes({480, 900});
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(split);
    refresh();
}

void FieldArea::refresh() {
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("list")}, [this](const QJsonDocument &doc, const QString &err) {
        if (doc.isNull()) {
            checklist_->setText(tr("Cannot read the fleet: %1").arg(err.toHtmlEscaped()));
            return;
        }
        fleet_ = doc.object();
        const QString keep = unit_->currentText();
        unit_->blockSignals(true);
        unit_->clear();
        for (const QJsonValue &u : fleet_.value(QStringLiteral("units")).toArray()) unit_->addItem(u.toObject().value(QStringLiteral("tail")).toString());
        unit_->blockSignals(false);
        if (unit_->count() == 0) {
            checklist_->setText(tr("No units yet. Add one in Design → Units."));
            return;
        }
        unit_->setCurrentText(keep);
        showUnit(unit_->currentText());
    });
}

void FieldArea::showUnit(const QString &tail) {
    QJsonObject unit;
    for (const QJsonValue &u : fleet_.value(QStringLiteral("units")).toArray())
        if (u.toObject().value(QStringLiteral("tail")).toString() == tail) unit = u.toObject();
    if (unit.isEmpty()) return;
    const QString model = unit.value(QStringLiteral("model")).toString();
    py::json(this, QStringLiteral("swarmnet.design"),
             {QStringLiteral("show"), model, QStringLiteral("--rev"), QString::number(unit.value(QStringLiteral("revision")).toInt())},
             [this, unit](const QJsonDocument &doc, const QString &err) {
                 if (doc.isNull()) {
                     checklist_->setText(err.toHtmlEscaped());
                     return;
                 }
                 const QJsonObject m = doc.object();
                 const QJsonObject core = fleet_.value(QStringLiteral("core_needs")).toObject();
                 QStringList have;
                 for (const QJsonValue &s : m.value(QStringLiteral("sensors")).toArray()) have << s.toString();
                 auto line = [](bool ok, const QString &text, const QColor &bad) {
                     return QStringLiteral("<div style='margin:3px 0'><span style='color:%1'>%2</span>&nbsp;&nbsp;%3</div>")
                         .arg((ok ? kAcid : bad).name(), ok ? QStringLiteral("■") : QStringLiteral("□"), text.toHtmlEscaped());
                 };
                 QString html = QStringLiteral("<div style='color:%1;font-size:13pt'>%2 · %3 REV %4 · NODE %5</div><br>")
                                    .arg(kBone.name(), unit.value(QStringLiteral("tail")).toString(), m.value(QStringLiteral("name")).toString().toUpper())
                                    .arg(m.value(QStringLiteral("revision")).toInt()).arg(unit.value(QStringLiteral("node_id")).toInt());
                 html += QStringLiteral("<div style='color:%1'>HARDWARE FOR THE ONBOARD CORE</div>").arg(kDim.name());
                 for (auto it = core.begin(); it != core.end(); ++it) {
                     const QString level = it.value().toArray().at(0).toString();
                     html += line(have.contains(it.key()), it.key().toUpper() + (have.contains(it.key()) ? QString() : QStringLiteral(": ") + it.value().toArray().at(1).toString()),
                                  level == QStringLiteral("error") ? kSignal : kWarn);
                 }
                 html += QStringLiteral("<br><div style='color:%1'>EXTENSIONS AND THEIR HARDWARE</div>").arg(kDim.name());
                 const QJsonObject needs = m.value(QStringLiteral("extension_needs")).toObject();
                 for (auto it = needs.begin(); it != needs.end(); ++it) {
                     QStringList missing;
                     for (const QJsonValue &n : it.value().toArray())
                         if (!have.contains(n.toString())) missing << n.toString();
                     html += line(missing.isEmpty(), it.key() + (missing.isEmpty() ? QString() : QStringLiteral(": missing ") + missing.join(QStringLiteral(", "))), kSignal);
                 }
                 const QString status = unit.value(QStringLiteral("status")).toString();
                 html += QStringLiteral("<br><div style='color:%1'>UNIT</div>").arg(kDim.name());
                 html += line(status == QStringLiteral("active"), tr("status: %1").arg(status), kWarn);
                 html += line(true, tr("%1 flight hours logged").arg(unit.value(QStringLiteral("flight_hours")).toDouble(), 0, 'f', 1), kWarn);
                 html += line(false, tr("battery charged, props and control surfaces checked (manual)"), kWarn);
                 checklist_->setText(html);
             });
}
