#include "Workspace.h"

#include "CodeEditor.h"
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
}  // namespace

// ================================================================ home
QList<HomeView::Area> HomeView::areas() {
    return {
        {QStringLiteral("operations"), QObject::tr("OPERATIONS"), QObject::tr("Command a running swarm: map, fleet, requests, software rollout")},
        {QStringLiteral("simulator"), QObject::tr("SIMULATOR"), QObject::tr("Pick a scenario, fly it live, record and replay")},
        {QStringLiteral("testing"), QObject::tr("TESTING"), QObject::tr("Python tests, scenario battery, fleet check, app tests")},
        {QStringLiteral("code"), QObject::tr("CODE"), QObject::tr("Onboard core, extensions, ground, design: edit and run")},
        {QStringLiteral("field"), QObject::tr("FIELD"), QObject::tr("Real drones: link, preflight checklist, logbook")},
        {QStringLiteral("design"), QObject::tr("DESIGN"), QObject::tr("Your drone models and units, aerodynamics, history")},
    };
}

HomeView::HomeView(QWidget *parent) : QWidget(parent) {
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setAttribute(Qt::WA_TranslucentBackground);
    status_ = QStringList(6, QString());
    live_ = QList<bool>(6, false);
    animTimer_.setInterval(16);
    connect(&animTimer_, &QTimer::timeout, this, &HomeView::stepAnim);
}

void HomeView::setStatus(int area, const QString &text, bool live) {
    status_[area] = text;
    live_[area] = live;
    update();
}

void HomeView::setFooter(const QString &text) {
    footer_ = text;
    update();
}

QRectF HomeView::tileRect(int i) const {
    const double top = 168, gap = 16, side = 40;
    const double w = (width() - 2 * side - 2 * gap) / 3.0;
    const double h = std::clamp((height() - top - 76 - gap) / 2.0, 150.0, 250.0);
    return QRectF(side + (i % 3) * (w + gap), top + (i / 3) * (h + gap), w, h);
}

namespace {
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

    // brand: rounded mint tile with the mark, then clean title
    drawMark(p, QRectF(44, 42, 52, 52));
    drawDisplay(p, QPointF(114, 46), QStringLiteral("SwarmNet"), 22.0, kBone);
    p.setFont(ui(10.5));
    p.setPen(kDim);
    p.drawText(QPointF(115, 92), tr("Ground control. Choose an area, or press its number."));

    const QList<Area> list = areas();
    for (int i = 0; i < list.size(); ++i) {
        const QRectF r = tileRect(i);
        const double hf = hoverFrac_[i];
        const bool hot = hf > 0.35;
        const QPainterPath shape = panelPath(r.adjusted(0.5, 0.5, -0.5, -0.5), kRadiusPanel);
        paintGlass(p, this, shape, true, hot);
        if (hf > 0.01) {  // smooth rising liquid-mint sheen on hover
            QLinearGradient g(r.bottomLeft(), r.topRight());
            g.setColorAt(0.0, alpha(kAcid, int(52 * hf)));
            g.setColorAt(0.55, alpha(kCyan, int(22 * hf)));
            g.setColorAt(1.0, alpha(kAcid, int(10 * hf)));
            p.fillPath(shape, g);
            p.setPen(QPen(alpha(kAcid, int(165 * hf)), 1.1));
            p.setBrush(Qt::NoBrush);
            p.drawPath(shape);
        }

        // pill key tag: the number that opens it
        const QRectF tag(r.left() + 22, r.top() + 20, 34, 22);
        p.setPen(QPen(hot ? kAcid : alpha(kAcid, 110), 1));
        p.setBrush(hot ? kAcid : alpha(kAcid, 20));
        p.drawPath(panelPath(tag.adjusted(0.5, 0.5, -0.5, -0.5), 11));
        p.setFont(ui(9.5, 600));
        p.setPen(hot ? kVoid : kAcid);
        p.drawText(tag, Qt::AlignCenter, QStringLiteral("%1").arg(i + 1, 2, 10, QLatin1Char('0')));

        const double gs = std::min(56.0, r.height() * 0.3);
        drawAreaGlyph(p, i, QRectF(r.right() - 34 - gs, r.top() + 34, gs, gs), hot ? kBone : alpha(kBone, 95),
                      hot ? kAcid : alpha(kAcid, 155));

        const double cap = std::clamp(r.width() / 17.0, 15.0, 22.0);
        drawDisplay(p, r.topLeft() + QPointF(22, r.height() * 0.42), list[i].title, cap, hot ? kAcid : kBone);
        p.setFont(ui(10.5));
        p.setPen(hot ? kBone : kDim);
        p.drawText(QRectF(r.left() + 22, r.top() + r.height() * 0.42 + cap + 14, r.width() - 44, 44), Qt::TextWordWrap, list[i].line);
        if (!status_[i].isEmpty()) {
            const QRectF sr(r.left() + 22, r.bottom() - 36, r.width() - 44, 20);
            p.setPen(QPen(QColor(255, 255, 255, 20), 1));
            p.drawLine(QPointF(r.left() + 22, sr.top() - 8), QPointF(r.right() - 22, sr.top() - 8));
            p.setPen(Qt::NoPen);
            p.setBrush(live_[i] ? kAcid : kDim);
            p.drawEllipse(QPointF(sr.left() + 3, sr.center().y()), 3, 3);
            p.setFont(ui(9.5, 500));
            p.setPen(live_[i] ? kAcid : kDim);
            p.drawText(sr.adjusted(14, 0, 0, 0), Qt::AlignLeft | Qt::AlignVCenter, status_[i].toUpper());
        }
    }
    p.setFont(ui(9.5));
    p.setPen(kDim);
    p.drawText(QRectF(44, height() - 44, width() - 88, 20), Qt::AlignLeft | Qt::AlignVCenter, footer_);
}

void HomeView::stepAnim() {
    bool settled = true;
    for (int i = 0; i < 6; ++i) {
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
    for (int i = 0; i < 6; ++i)
        if (tileRect(i).contains(e->position())) h = i;
    if (h != hover_) {
        hover_ = h;
        setCursor(h >= 0 ? Qt::PointingHandCursor : Qt::ArrowCursor);
        if (reducedMotion()) {
            for (int i = 0; i < 6; ++i) hoverFrac_[i] = (i == hover_) ? 1.0 : 0.0;
            animTimer_.stop();
            update();
        } else if (!animTimer_.isActive()) {
            animTimer_.start();
        }
    }
}

void HomeView::mousePressEvent(QMouseEvent *e) {
    for (int i = 0; i < 6; ++i)
        if (tileRect(i).contains(e->position())) emit areaChosen(i);
}

void HomeView::keyPressEvent(QKeyEvent *e) {
    if (e->key() >= Qt::Key_1 && e->key() <= Qt::Key_6) emit areaChosen(e->key() - Qt::Key_1);
    else QWidget::keyPressEvent(e);
}

// ================================================================ run panel
RunPanel::RunPanel(QWidget *parent) : QWidget(parent) {
    jobs_ = new QWidget;
    auto *jl = new QHBoxLayout(jobs_);
    jl->setContentsMargins(0, 0, 0, 0);
    jl->setSpacing(8);
    jl->addStretch(1);
    stop_ = new QPushButton(tr("STOP"));
    stop_->setProperty("kind", "danger");
    stop_->setEnabled(false);
    connect(stop_, &QPushButton::clicked, this, [this]() { proc_.kill(); });
    jl->addWidget(stop_);
    status_ = new QLabel(tr("IDLE"));
    status_->setFont(ui(11, 500));
    status_->setStyleSheet(QStringLiteral("color: %1;").arg(kDim.name()));
    console_ = new QPlainTextEdit;
    console_->setReadOnly(true);
    console_->setMaximumBlockCount(8000);
    console_->setFont(mono(10));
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
        status_->setText(ok ? tr("■ %1 PASSED  (%2 S)").arg(current_, secs) : tr("■ %1 FAILED  (EXIT %2, %3 S)").arg(current_).arg(code).arg(secs));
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
    status_->setText(tr("▶ %1 RUNNING…").arg(label));
    status_->setStyleSheet(QStringLiteral("color: %1;").arg(kWarn.name()));
    for (QPushButton *b : jobs_->findChildren<QPushButton *>()) b->setEnabled(b == stop_);
    clock_.start();
    proc_.start(prog, args);
}

// ================================================================ simulator
SimulatorArea::SimulatorArea(QWidget *parent) : QWidget(parent) {
    list_ = new QListWidget;
    list_->setFont(ui(11));
    title_ = new QLabel;
    title_->setFont(ui(14, 500));
    desc_ = dim(QString());
    desc_->setStyleSheet(QStringLiteral("color: %1;").arg(kBone.name()));
    speed_ = new QDoubleSpinBox;
    speed_->setRange(0.5, 50);
    speed_->setValue(5);
    speed_->setPrefix(tr("SPEED "));
    speed_->setSuffix(QStringLiteral("×"));
    speed_->setToolTip(tr("Simulated seconds per real second"));
    auto *live = cmdButton(tr("FLY LIVE"), "primary");
    live->setToolTip(tr("Start this scenario as a live backend, then command it in Operations"));
    auto *stop = cmdButton(tr("STOP LIVE"), "danger");
    runner_ = new RunPanel;
    auto *check = cmdButton(tr("RUN CHECKS"));
    check->setToolTip(tr("Run the scenario headless and evaluate its [checks]"));
    auto *record = cmdButton(tr("RECORD REPLAY"));
    record->setToolTip(tr("Run headless and save a replay to out/<scenario>.json for the viewer"));
    connect(live, &QPushButton::clicked, this, [this]() { emit startLive(scenario(), speed()); });
    connect(stop, &QPushButton::clicked, this, &SimulatorArea::stopLive);
    connect(check, &QPushButton::clicked, this, [this]() {
        runner_->run(tr("CHECKS"), QStringLiteral("python"), {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), scenario(), QStringLiteral("-v")});
    });
    connect(record, &QPushButton::clicked, this, [this]() {
        const QString name = QFileInfo(scenario()).completeBaseName();
        runner_->run(tr("RECORD"), QStringLiteral("python"),
                     {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), scenario(), QStringLiteral("--record"), QStringLiteral("out/%1.json").arg(name)});
    });
    runner_->addJob(tr("ALL SCENARIOS"), tr("The whole battery, single-drone and swarm, with comparisons"), QStringLiteral("python"),
                    {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), QStringLiteral("scenarios"), QStringLiteral("--compare"), QStringLiteral("-v")});
    connect(list_, &QListWidget::currentRowChanged, this, [this](int) {
        QListWidgetItem *it = list_->currentItem();
        if (!it) return;
        title_->setText(it->text());
        desc_->setText(it->data(Qt::UserRole + 1).toString());
    });

    auto *scenarios = new Plate(tr("Scenarios"));
    scenarios->body()->addWidget(list_);
    auto *detail = new Plate(tr("Scenario"));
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
    detail->body()->addLayout(buttons);
    detail->body()->addWidget(runner_, 1);
    auto *split = new QSplitter;
    split->addWidget(scenarios);
    split->addWidget(detail);
    split->setSizes({380, 1000});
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
    for (const QString &f : files) {
        QFile file(dir.filePath(f));
        QString desc;
        if (file.open(QIODevice::ReadOnly)) desc = descRe.match(QString::fromUtf8(file.readAll())).captured(1);
        auto *it = new QListWidgetItem(f.chopped(5).toUpper());
        it->setData(Qt::UserRole, QStringLiteral("scenarios/") + f);
        it->setData(Qt::UserRole + 1, desc);
        it->setToolTip(desc);
        list_->addItem(it);
    }
    for (int i = 0; i < list_->count(); ++i)
        if (list_->item(i)->text() == QStringLiteral("SWARM_CONTESTED")) list_->setCurrentRow(i);
    if (list_->currentRow() < 0) list_->setCurrentRow(0);
}

QString SimulatorArea::scenario() const {
    return list_->currentItem() ? list_->currentItem()->data(Qt::UserRole).toString() : QString();
}

double SimulatorArea::speed() const { return speed_->value(); }

// ================================================================ testing
TestingArea::TestingArea(QWidget *parent) : QWidget(parent) {
    runner_ = new RunPanel;
    summary_ = new QLabel(tr("Nothing run yet in this session."));
    summary_->setFont(ui(11));
    const QString py = QStringLiteral("python");
    runner_->addJob(tr("PYTHON TESTS"), tr("pytest: unit, architecture, design and scenario tests"), py, {QStringLiteral("-m"), QStringLiteral("pytest"), QStringLiteral("-q")});
    runner_->addJob(tr("SCENARIO BATTERY"), tr("Every scenario with its checks"), py,
                    {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), QStringLiteral("scenarios"), QStringLiteral("--compare")});
    runner_->addJob(tr("FLEET CHECK"), tr("Validate fleet/: models, units, hardware vs extensions"), py,
                    {QStringLiteral("-m"), QStringLiteral("swarmnet.design"), QStringLiteral("check")});
    runner_->addJob(tr("LINT"), tr("ruff check"), py, {QStringLiteral("-m"), QStringLiteral("ruff"), QStringLiteral("check"), QStringLiteral(".")});
    const QString appTests = QCoreApplication::applicationDirPath() + QStringLiteral("/gcs_tests");
    QPushButton *app = runner_->addJob(tr("APP TESTS"), tr("The desktop app's own tests (gcs_tests)"), appTests, {});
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
    auto *plate = new Plate(tr("Testing"));
    plate->body()->addWidget(dim(tr("Everything here must pass before a commit. Each job runs in the repository with its own venv.")));
    plate->body()->addWidget(summary_);
    plate->body()->addWidget(runner_, 1);
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(plate);
}

// ================================================================ code map
CodeMapArea::CodeMapArea(CodeEditor *editor, QWidget *parent) : QWidget(parent), editor_(editor) {
    map_ = new QTreeWidget;
    map_->setHeaderHidden(true);
    map_->setColumnCount(1);
    map_->setFont(ui(11));
    map_->setIndentation(16);
    connect(map_, &QTreeWidget::currentItemChanged, this, [this](QTreeWidgetItem *it) {
        if (!it) return;
        const QString path = it->data(0, Qt::UserRole).toString();
        if (!path.isEmpty()) editor_->showFolder(paths::repoRoot() + QLatin1Char('/') + path);
    });
    auto *mapPlate = new Plate(tr("Code map"));
    mapPlate->body()->addWidget(map_);
    mapPlate->setMinimumWidth(220);
    auto *split = new QSplitter;
    split->addWidget(mapPlate);
    split->addWidget(editor_);
    split->setSizes({360, 1100});
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(split);
    refresh();
}

void CodeMapArea::refresh() {
    map_->clear();
    struct Section { QString title, path, line; };
    const QList<Section> sections = {
        {tr("ONBOARD CORE"), QStringLiteral("src/swarmnet/backbone"), tr("Runs on every drone: navigation, swarm, comms, platform, drivers")},
        {tr("EXTENSIONS"), QStringLiteral("src/swarmnet/extensions"), tr("Optional missions; each declares the hardware it needs")},
        {tr("CONTRACTS"), QStringLiteral("src/swarmnet/contracts"), tr("The interface between everything: messages, topics, extension API")},
        {tr("GROUND"), QStringLiteral("src/swarmnet/ground"), tr("Ground station, logins, audit, viewer")},
        {tr("DESIGN"), QStringLiteral("src/swarmnet/design"), tr("Models, units, vortex lattice, performance")},
        {tr("SIMULATOR"), QStringLiteral("src/swarmnet/sim"), tr("Swarm and single-drone simulators, PX4/Gazebo bridges")},
        {tr("FLEET DATA"), QStringLiteral("fleet"), tr("Your drone designs and physical units (TOML)")},
        {tr("SCENARIOS"), QStringLiteral("scenarios"), tr("Simulated missions with pass/fail checks")},
        {tr("TESTS"), QStringLiteral("tests"), tr("pytest suites")},
        {tr("DESKTOP APP"), QStringLiteral("gcs/src"), tr("This app (C++ / Qt 6)")},
        {tr("DOCS"), QStringLiteral("docs"), tr("Architecture, roadmap, hardware plan, ADRs")},
    };
    QTreeWidgetItem *extItem = nullptr;
    for (const Section &s : sections) {
        auto *it = new QTreeWidgetItem(map_, {s.title});
        it->setData(0, Qt::UserRole, s.path);
        it->setToolTip(0, s.line + QStringLiteral("\n") + s.path);
        it->setForeground(0, s.title == tr("ONBOARD CORE") || s.title == tr("EXTENSIONS") ? kAcid : kBone);
        if (s.path.endsWith(QStringLiteral("/extensions"))) extItem = it;
        if (s.path.endsWith(QStringLiteral("/backbone"))) {
            for (const QString &sub : {QStringLiteral("navigation"), QStringLiteral("swarm"), QStringLiteral("comms"), QStringLiteral("platform"), QStringLiteral("drivers")}) {
                auto *c = new QTreeWidgetItem(it, {sub.toUpper()});
                c->setData(0, Qt::UserRole, s.path + QLatin1Char('/') + sub);
            }
        }
    }
    map_->expandAll();
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("list")}, [this, extItem](const QJsonDocument &doc, const QString &) {
        if (!extItem || doc.isNull()) return;
        const QJsonObject exts = doc.object().value(QStringLiteral("extensions")).toObject();
        for (auto it = exts.begin(); it != exts.end(); ++it) {
            QStringList needs;
            for (const QJsonValue &v : it.value().toArray()) needs << v.toString();
            // entry point "small_uav_detector" lives in the package that registers it: find by name
            QString pkg;
            for (const QString &d : QDir(paths::repoRoot() + QStringLiteral("/src/swarmnet/extensions")).entryList(QDir::Dirs | QDir::NoDotAndDotDot)) {
                QFile f(paths::repoRoot() + QStringLiteral("/src/swarmnet/extensions/") + d + QStringLiteral("/__init__.py"));
                if (f.open(QIODevice::ReadOnly) && f.readAll().contains(QStringLiteral("name=\"%1\"").arg(it.key()).toUtf8())) pkg = d;
            }
            auto *c = new QTreeWidgetItem(extItem, {it.key().toUpper() + (needs.isEmpty() ? QString() : QStringLiteral("  ← ") + needs.join(QStringLiteral(", ")).toUpper())});
            c->setToolTip(0, needs.isEmpty() ? tr("needs no special hardware") : tr("needs: %1").arg(needs.join(QStringLiteral(", "))));
            if (!pkg.isEmpty()) c->setData(0, Qt::UserRole, QStringLiteral("src/swarmnet/extensions/") + pkg);
        }
        extItem->setExpanded(true);
    });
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
    auto *connectBtn = cmdButton(tr("CONNECT (MAVLINK)"));
    connectBtn->setEnabled(false);
    connectBtn->setToolTip(tr("Phase W6: an autopilot-neutral MAVLink link"));

    auto *status = new Plate(tr("Link"));
    status->setStatus(tr("not built yet · phase W6"));
    status->body()->addWidget(dim(tr("This area will fly your real drones: a MAVLink link that works with ArduPilot (recommended for winged and quadplane "
                                     "aircraft) or PX4, telemetry, arming checks from the unit's model, mode changes, mission upload, and logbook "
                                     "entries written by each flight. Until then, the PX4 bridge can be tried against its built-in stand-in below.")));
    auto *runner = new RunPanel;
    runner->addJob(tr("PX4 STAND-IN FLIGHT"), tr("One drone through the MAVLink bridge against the built-in PX4 stand-in"), QStringLiteral("python"),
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
