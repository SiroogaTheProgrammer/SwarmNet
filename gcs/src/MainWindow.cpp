#include "MainWindow.h"

#include "CodeEditor.h"
#include "LoginDialog.h"
#include "MapView.h"
#include "Paths.h"
#include "Imagery.h"
#include "Plate.h"
#include "Theme.h"
#include "ReleasePanel.h"
#include "SelfUpdatePanel.h"
#include "Totp.h"

#include <QApplication>
#include <QDateTime>
#include <QFile>
#include <QJsonDocument>

#include <QAction>
#include <QCloseEvent>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QInputDialog>
#include <QSpinBox>
#include <QJsonArray>
#include <QLabel>
#include <QListWidget>
#include <QMenu>
#include <QMessageBox>
#include <QWidgetAction>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QSplitter>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QHBoxLayout>
#include <QStackedWidget>
#include <QTabBar>
#include <QToolButton>
#include <QVBoxLayout>

namespace {
const char *kLevel[] = {"NOMINAL", "DEGRADED", "LOST"};
QColor sevColor(const QString &sev) {
    return sev == QStringLiteral("critical") ? theme::kHostile
           : sev == QStringLiteral("warning") ? theme::kUnknown
                                              : theme::kBone;
}
QPushButton *button(const QString &text, const char *kind) {
    auto *b = new QPushButton(text);
    b->setProperty("kind", kind);
    return b;
}
}  // namespace

MainWindow::MainWindow() {
    setWindowTitle(tr("SwarmNet Ground Control %1").arg(QStringLiteral(GCS_VERSION)));
    const QString saved = QSettings().value(QStringLiteral("serverUrl")).toString();
    if (!saved.isEmpty()) api_.setBaseUrl(QUrl(saved));

    stack_ = new QStackedWidget;
    stack_->addWidget(buildOperations());
    releases_ = new ReleasePanel(&api_);
    stack_->addWidget(releases_);
    code_ = new CodeEditor;
    stack_->addWidget(code_);
    selfUpdate_ = new SelfUpdatePanel;
    stack_->addWidget(selfUpdate_);
    backendLog_ = new QPlainTextEdit;
    backendLog_->setReadOnly(true);
    backendLog_->setMaximumBlockCount(3000);
    // LOG: everything that scrolls lives here, off the operations screen
    events_ = new QListWidget;
    audit_ = new QListWidget;
    for (QListWidget *l : {events_, audit_}) l->setFont(theme::ui(11));
    auto *logs = new QTabWidget;
    logs->addTab(events_, tr("EVENTS"));
    logs->addTab(audit_, tr("AUDIT"));
    logs->addTab(backendLog_, tr("BACKEND"));
    stack_->addWidget(logs);
    auto *central = new QWidget;
    central->setObjectName(QStringLiteral("window"));
    auto *cl = new QVBoxLayout(central);
    cl->setContentsMargins(10, 10, 10, 6);
    cl->addWidget(stack_);
    setCentralWidget(central);
    buildToolbar();
    statusLabel_ = new QLabel(tr("No backend"));  // the latest event, one line
    statusBar()->addWidget(statusLabel_, 1);
    statusBar()->addPermanentWidget(clock_);
    statusBar()->setSizeGripEnabled(false);
    connect(&backend_, &BackendProcess::output, backendLog_, &QPlainTextEdit::appendPlainText);
    connect(&backend_, &BackendProcess::ready, this, [this](const QUrl &url) {
        api_.setBaseUrl(url);
        statusBar()->showMessage(tr("Backend ready on %1").arg(url.toString()), 5000);
        showLogin();
    });
    connect(&backend_, &BackendProcess::stopped, this, [this](int code) {
        backendLog_->appendPlainText(tr("backend exited (%1)").arg(code));
        updateControls();
    });
    connect(code_, &CodeEditor::restartBackendRequested, this, &MainWindow::startBackend);
    connect(releases_, &ReleasePanel::keyCreated, this, [this]() {
        if (backend_.running() && QMessageBox::question(this, tr("Release key"), tr("Restart the backend now so the "
                                                                                  "drones trust the new key?")) == QMessageBox::Yes)
            startBackend();
    });
    connect(selfUpdate_, &SelfUpdatePanel::aboutToRestart, this, [this]() { backend_.stop(); });
    connect(&api_, &ApiClient::sessionExpired, this, [this]() {
        statusBar()->showMessage(tr("Session expired: log in again"), 8000);
        updateControls();
    });
    connect(&poll_, &QTimer::timeout, this, &MainWindow::poll);
    poll_.start(500);
    setCursor(theme::bigArrow());
    map_->setCursor(theme::mapCrosshair());
    resize(1500, 900);
    setImagery(QSettings().value(QStringLiteral("imagery"), QStringLiteral("none")).toString());
    updateControls();
}

void MainWindow::buildToolbar() {
    // the command strip: brand, mission clock, modes, backend controls, operator and link
    auto *strip = new QWidget;
    strip->setObjectName(QStringLiteral("strip"));
    auto *lay = new QHBoxLayout(strip);
    lay->setContentsMargins(14, 0, 14, 0);
    lay->setSpacing(6);
    clock_ = new theme::DotLabel(2.2, theme::kAcid);  // mission time, small, bottom right
    clock_->setText(QStringLiteral("T+00:00:00"));
    clock_->setToolTip(tr("Mission time"));
    modes_ = new QTabBar;
    modes_->setObjectName(QStringLiteral("modes"));
    modes_->setDrawBase(false);
    modes_->setExpanding(false);
    for (const QString &m : {tr("OPERATIONS"), tr("SOFTWARE"), tr("CODE"), tr("UPDATE"), tr("LOG")}) modes_->addTab(m);
    modes_->setUsesScrollButtons(false);
    modes_->setElideMode(Qt::ElideNone);
    modes_->setMinimumWidth(modes_->sizeHint().width());
    connect(modes_, &QTabBar::currentChanged, stack_, &QStackedWidget::setCurrentIndex);

    scenario_ = new QComboBox;
    for (const QString &f : QDir(paths::repoRoot() + QStringLiteral("/scenarios")).entryList({QStringLiteral("swarm_*.toml")}))
        scenario_->addItem(f.mid(6).chopped(5), QStringLiteral("scenarios/") + f);
    scenario_->setCurrentText(QSettings().value(QStringLiteral("scenario"), QStringLiteral("cyber")).toString());
    scenario_->setToolTip(tr("Scenario for the backend"));
    speed_ = new QDoubleSpinBox;
    speed_->setRange(0.5, 50);
    speed_->setValue(5);
    speed_->setSuffix(QStringLiteral("×"));
    speed_->setToolTip(tr("Simulated seconds per real second"));
    // everything that is not an operation lives in one menu; the strip keeps only what you use
    auto act = [&](const QString &text, auto slot, bool checkable, const QKeySequence &key) {
        auto *a = new QAction(text, this);
        a->setCheckable(checkable);
        a->setShortcut(key);
        connect(a, checkable ? &QAction::toggled : &QAction::triggered, this, slot);
        addAction(a);  // shortcuts work while the menu is closed
        return a;
    };
    truthAct_ = act(tr("TRUTH VIEW"), [this](bool on) { map_->setTruth(on); }, true, QKeySequence(Qt::Key_T));
    sweepAct_ = act(tr("RADAR SWEEP"), [this](bool on) { map_->setSweep(on); }, true, QKeySequence(Qt::Key_S));
    sweepAct_->setChecked(QSettings().value(QStringLiteral("sweep"), true).toBool());
    connect(sweepAct_, &QAction::toggled, this, [](bool on) { QSettings().setValue(QStringLiteral("sweep"), on); });
    pauseAct_ = act(tr("PAUSE"), [this](bool on) { api_.pause(on, nullptr); }, true, QKeySequence(Qt::Key_Space));
    loginAct_ = act(tr("LOG IN"), [this]() {
        if (api_.loggedIn()) {
            api_.logout();
            updateControls();
        } else {
            showLogin();
        }
    }, false, QKeySequence());
    logoutAct_ = loginAct_;

    auto *menu = new QMenu(this);
    operatorAct_ = menu->addAction(QString());
    operatorAct_->setEnabled(false);
    menu->addAction(loginAct_);
    menu->addSeparator();
    menu->addAction(truthAct_);
    menu->addAction(sweepAct_);
    connect(menu->addAction(tr("SATELLITE LOCATION…")), &QAction::triggered, this, &MainWindow::askSatelliteLocation);
    menu->addSeparator();
    auto *sim = new QWidget;  // simulated backend: scenario, speed, start/stop
    auto *simL = new QGridLayout(sim);
    simL->setContentsMargins(12, 6, 12, 6);
    auto *simTitle = new QLabel(tr("SIM BACKEND"));
    simTitle->setObjectName(QStringLiteral("dim"));
    auto *startBtn = new QPushButton(tr("START"));
    startBtn->setProperty("kind", "command");
    connect(startBtn, &QPushButton::clicked, this, [this, menu]() {
        menu->close();
        startBackend();
    });
    auto *stopBtn = new QPushButton(tr("STOP"));
    connect(stopBtn, &QPushButton::clicked, this, [this]() { backend_.stop(); });
    simL->addWidget(simTitle, 0, 0, 1, 2);
    simL->addWidget(scenario_, 1, 0);
    simL->addWidget(speed_, 1, 1);
    simL->addWidget(startBtn, 2, 0);
    simL->addWidget(stopBtn, 2, 1);
    auto *simAct = new QWidgetAction(this);
    simAct->setDefaultWidget(sim);
    menu->addAction(simAct);

    lay->addWidget(modes_);
    lay->addStretch(1);
    link_ = new QLabel;
    link_->setFont(theme::mono(10.5));
    lay->addWidget(link_);
    lay->addSpacing(8);
    auto *pauseBtn = new QToolButton;
    pauseBtn->setDefaultAction(pauseAct_);
    pauseBtn->setToolTip(tr("Pause the mission (Space)"));
    lay->addWidget(pauseBtn);
    auto *menuBtn = new QToolButton;
    menuBtn->setText(QStringLiteral("≡"));
    menuBtn->setObjectName(QStringLiteral("menuButton"));
    menuBtn->setToolTip(tr("Session, view and simulator"));
    menuBtn->setMenu(menu);
    menuBtn->setPopupMode(QToolButton::InstantPopup);
    lay->addWidget(menuBtn);
    strip->setFixedHeight(56);
    setMenuWidget(strip);
}

QWidget *MainWindow::buildOperations() {
    map_ = new MapView;
    connect(map_, &MapView::selectionChanged, this, [this](const QSet<int> &ids) { setSelection(ids, false); });
    connect(map_, &MapView::pointPicked, this, [this](QPointF w) {
        for (QDoubleSpinBox *b : {pointX_, pointY_}) b->blockSignals(true);
        pointX_->setValue(w.x());
        pointY_->setValue(w.y());
        for (QDoubleSpinBox *b : {pointX_, pointY_}) b->blockSignals(false);
        picked_ = w;
        havePicked_ = true;
        updateControls();
    });
    connect(map_, &MapView::satelliteLocationRequested, this, &MainWindow::askSatelliteLocation);
    connect(map_, &MapView::imageryChanged, this, [this](MapView::Imagery mode) {
        static const char *names[] = {"none", "sim", "satellite"};
        QSettings().setValue(QStringLiteral("imagery"), QString::fromLatin1(names[int(mode)]));
        if (mode == MapView::Imagery::SimTerrain) fetchTerrain();
    });
    {
        QSettings st;
        map_->satellite()->setAnchor(st.value(QStringLiteral("imagery/lat"), map_->satellite()->lat()).toDouble(),
                                     st.value(QStringLiteral("imagery/lon"), map_->satellite()->lon()).toDouble());
    }

    fleet_ = new QTableWidget(0, 3);
    fleet_->horizontalHeader()->hide();
    fleet_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    fleet_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    fleet_->setShowGrid(false);
    fleet_->verticalHeader()->setDefaultSectionSize(38);
    fleet_->verticalHeader()->hide();
    fleet_->setSelectionBehavior(QAbstractItemView::SelectRows);
    fleet_->setSelectionMode(QAbstractItemView::ExtendedSelection);  // Ctrl/Shift for several
    fleet_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    connect(fleet_, &QTableWidget::itemSelectionChanged, this, [this]() {
        QSet<int> ids;
        for (const QModelIndex &i : fleet_->selectionModel()->selectedRows())
            ids.insert(fleet_->item(i.row(), 0)->data(Qt::UserRole).toInt());
        setSelection(ids, true);
    });

    // exact parameters: the point (right-click the map, or type it), altitude, speed, orbit
    auto spin = [](int lo, int hi, int value, const QString &suffix, const QString &special = QString()) {
        auto *b = new QSpinBox;
        b->setRange(lo, hi);
        b->setValue(value);
        b->setSuffix(suffix);
        if (!special.isEmpty()) b->setSpecialValueText(special);  // the minimum means "leave as is"
        b->setButtonSymbols(QAbstractSpinBox::NoButtons);
        b->setAlignment(Qt::AlignRight);
        return b;
    };
    pointX_ = new QDoubleSpinBox;
    pointY_ = new QDoubleSpinBox;
    for (QDoubleSpinBox *b : {pointX_, pointY_}) {
        b->setRange(-100000, 100000);
        b->setDecimals(0);
        b->setSuffix(QStringLiteral(" M"));
        b->setButtonSymbols(QAbstractSpinBox::NoButtons);
        b->setAlignment(Qt::AlignRight);
        connect(b, &QDoubleSpinBox::valueChanged, this, [this]() {
            picked_ = QPointF(pointX_->value(), pointY_->value());
            havePicked_ = true;
            map_->setPicked(picked_);
            updateControls();
        });
    }
    pointX_->setPrefix(QStringLiteral("E "));
    pointY_->setPrefix(QStringLiteral("N "));
    pointX_->setToolTip(tr("Metres east. Right-click the map to pick a point"));
    pointY_->setToolTip(tr("Metres north. Right-click the map to pick a point"));
    altBox_ = spin(19, 150, 19, QStringLiteral(" M"), tr("ALT AUTO"));
    altBox_->setPrefix(QStringLiteral("ALT "));
    altBox_->setToolTip(tr("Altitude, 20-150 m. AUTO keeps the mission altitude"));
    speedBox_ = spin(1, 20, 1, QStringLiteral(" M/S"), tr("SPD AUTO"));
    speedBox_->setPrefix(QStringLiteral("SPD "));
    speedBox_->setToolTip(tr("Cruise speed, 2-20 m/s. AUTO keeps the current speed"));
    radiusBox_ = spin(20, 2000, 150, QStringLiteral(" M"));
    radiusBox_->setPrefix(QStringLiteral("R "));
    radiusBox_->setToolTip(tr("Orbit radius"));
    durationBox_ = spin(10, 3600, 120, QStringLiteral(" S"));
    durationBox_->setPrefix(QStringLiteral("FOR "));
    durationBox_->setToolTip(tr("How long to orbit before resuming the survey"));

    gotoBtn_ = button(tr("GO TO"), "command");
    gotoBtn_->setToolTip(tr("Fly to the point and hover there until Resume. Several drones spread around it"));
    investigateBtn_ = button(tr("ORBIT"), "command");
    investigateBtn_->setToolTip(tr("Circle the point at the radius, then resume the survey"));
    holdBtn_ = button(tr("HOLD"), "command");
    holdBtn_->setToolTip(tr("Hover where it is now until Resume"));
    flightBtn_ = button(tr("SET FLIGHT"), "command");
    flightBtn_->setToolTip(tr("Keep this speed and altitude from now on"));
    rtbBtn_ = button(tr("RETURN TO BASE"), "command");
    resumeBtn_ = button(tr("RESUME"), "command");
    resumeBtn_->setToolTip(tr("Back to the assigned survey"));
    lostBtn_ = button(tr("DECLARE LOST"), "danger");
    cmdMsg_ = new QLabel;
    cmdMsg_->setObjectName(QStringLiteral("dim"));
    cmdMsg_->setWordWrap(true);
    cmdMsg_->hide();  // shown once a command has a result
    auto flightArgs = [this](bool forOrbit) {
        QJsonObject a;
        if (altBox_->value() != altBox_->minimum()) a.insert(QStringLiteral("alt_m"), altBox_->value());
        if (!forOrbit && speedBox_->value() != speedBox_->minimum()) a.insert(QStringLiteral("speed_mps"), speedBox_->value());
        if (forOrbit) {
            a.insert(QStringLiteral("radius_m"), radiusBox_->value());
            a.insert(QStringLiteral("duration_s"), durationBox_->value());
        }
        return a;
    };
    connect(gotoBtn_, &QPushButton::clicked, this, [this, flightArgs]() {
        QJsonObject a = flightArgs(false);
        a.remove(QStringLiteral("speed_mps"));
        sendCommand(QStringLiteral("goto"), a, true);
    });
    connect(investigateBtn_, &QPushButton::clicked, this, [this, flightArgs]() { sendCommand(QStringLiteral("investigate"), flightArgs(true), true); });
    connect(holdBtn_, &QPushButton::clicked, this, [this]() { sendCommand(QStringLiteral("hold")); });
    connect(flightBtn_, &QPushButton::clicked, this, [this, flightArgs]() { sendCommand(QStringLiteral("set_flight"), flightArgs(false)); });
    connect(rtbBtn_, &QPushButton::clicked, this, [this]() { sendCommand(QStringLiteral("rtb")); });
    connect(resumeBtn_, &QPushButton::clicked, this, [this]() { sendCommand(QStringLiteral("resume")); });
    connect(lostBtn_, &QPushButton::clicked, this, [this]() {
        if (sel_.size() != 1) return;
        if (QMessageBox::question(this, tr("DECLARE LOST"),
                                  tr("Declare D%1 lost? It is removed from the quorum and, on a secure mesh, its keys "
                                     "are revoked.").arg(*sel_.begin())) == QMessageBox::Yes)
            sendCommand(QStringLiteral("declare_lost"));
    });
    for (QSpinBox *b : {altBox_, speedBox_}) connect(b, &QSpinBox::valueChanged, this, &MainWindow::updateControls);
    cmdPlate_ = new Plate(tr("Command"));
    auto *cg = new QGridLayout;
    cg->setHorizontalSpacing(8);
    cg->setVerticalSpacing(6);
    auto label = [](const QString &t) {
        auto *l = new QLabel(t);
        l->setObjectName(QStringLiteral("dim"));
        return l;
    };
    int row = 0;
    cg->addWidget(label(tr("POINT")), row, 0);
    cg->addWidget(pointX_, row, 1);
    cg->addWidget(pointY_, row, 2);
    cg->addWidget(label(tr("FLIGHT")), ++row, 0);
    cg->addWidget(altBox_, row, 1);
    cg->addWidget(speedBox_, row, 2);
    cg->addWidget(label(tr("ORBIT")), ++row, 0);
    cg->addWidget(radiusBox_, row, 1);
    cg->addWidget(durationBox_, row, 2);
    auto *buttons = new QGridLayout;
    buttons->setSpacing(6);
    buttons->addWidget(gotoBtn_, 0, 0);
    buttons->addWidget(investigateBtn_, 0, 1);
    buttons->addWidget(holdBtn_, 1, 0);
    buttons->addWidget(flightBtn_, 1, 1);
    buttons->addWidget(rtbBtn_, 2, 0);
    buttons->addWidget(resumeBtn_, 2, 1);
    buttons->addWidget(lostBtn_, 3, 0, 1, 2);
    cmdPlate_->body()->addLayout(cg);
    cmdPlate_->body()->addSpacing(4);
    cmdPlate_->body()->addLayout(buttons);
    cmdPlate_->body()->addWidget(cmdMsg_);
    cmdPlate_->hide();  // only while drones are selected

    tasks_ = new QListWidget;
    tasks_->setFont(theme::ui(11));
    approveBtn_ = button(tr("APPROVE"), "command");
    rejectBtn_ = button(tr("REJECT"), "");
    connect(approveBtn_, &QPushButton::clicked, this, [this]() { decideSelectedTask(true); });
    connect(rejectBtn_, &QPushButton::clicked, this, [this]() { decideSelectedTask(false); });
    connect(tasks_, &QListWidget::currentRowChanged, this, &MainWindow::updateControls);
    taskPlate_ = new Plate(tr("Request"));
    auto *tl = new QGridLayout;
    tl->addWidget(tasks_, 0, 0, 1, 2);
    tl->addWidget(approveBtn_, 1, 0);
    tl->addWidget(rejectBtn_, 1, 1);
    taskPlate_->body()->addLayout(tl);
    taskPlate_->setAttention(true);
    taskPlate_->hide();  // only while a request waits for the operator

    fleetPlate_ = new Plate(tr("Fleet"));
    fleetPlate_->body()->addWidget(fleet_);

    // one narrow column beside the map: the fleet always, the rest only when it needs you
    auto *right = new QWidget;
    right->setFixedWidth(430);
    auto *rl = new QVBoxLayout(right);
    rl->setContentsMargins(0, 0, 0, 0);
    rl->setSpacing(10);
    rl->addWidget(fleetPlate_);
    rl->addWidget(cmdPlate_);
    rl->addWidget(taskPlate_);
    rl->addStretch(1);
    auto *split = new QWidget;
    auto *sl = new QHBoxLayout(split);
    sl->setContentsMargins(0, 0, 0, 0);
    sl->setSpacing(10);
    sl->addWidget(map_, 1);
    sl->addWidget(right);
    return split;
}

void MainWindow::startBackend() {
    QSettings().setValue(QStringLiteral("scenario"), scenario_->currentText());
    api_.logout();
    next_ = 0;
    backendLog_->clear();
    backend_.start(scenario_->currentData().toString(), 8766, speed_->value());
    statusBar()->showMessage(tr("Starting backend…"));
}

void MainWindow::showLogin() {
    LoginDialog dlg(&api_, backend_.demoUsersFile(), this);
    if (dlg.exec() == QDialog::Accepted) next_ = 0;
    updateControls();
}

void MainWindow::poll() {
    if (!api_.loggedIn() || inFlight_) return;
    inFlight_ = true;
    api_.state(next_, [this](int status, const QJsonObject &st) {
        inFlight_ = false;
        if (status != 200) {
            statusLabel_->setText(tr("Backend unreachable (%1)").arg(status ? QString::number(status) : st.value(QStringLiteral("error")).toString()));
            return;
        }
        applyState(st);
    });
}

void MainWindow::applyState(const QJsonObject &st) {
    if (st.contains(QStringLiteral("meta")))
        scenarioName_ = st.value(QStringLiteral("meta")).toObject().value(QStringLiteral("name")).toString();
    if (st.contains(QStringLiteral("meta"))) {
        map_->setStatic(st.value(QStringLiteral("meta")).toObject(), st.value(QStringLiteral("static")).toObject());
        terrainFetched_ = false;  // a new run may have a new world
        if (map_->imagery() == MapView::Imagery::SimTerrain) fetchTerrain();
    }
    const QJsonArray frames = st.value(QStringLiteral("frames")).toArray();
    next_ = st.value(QStringLiteral("next")).toInt(next_);
    if (!frames.isEmpty()) {
        const QJsonObject frame = frames.last().toObject();
        map_->setFrame(frame);
        updateFleet(frame, st.value(QStringLiteral("fleet")).toArray());
    }
    // tasks
    const int keep = tasks_->currentRow();
    tasks_->clear();
    for (const QJsonValue &tv : st.value(QStringLiteral("tasks")).toArray()) {
        const QJsonObject t = tv.toObject();
        if (t.value(QStringLiteral("status")).toString() != QStringLiteral("pending")) continue;  // decided ones: LOG > AUDIT
        auto *item = new QListWidgetItem(QStringLiteral("#%1  %2").arg(t.value(QStringLiteral("id")).toInt())
                                             .arg(t.value(QStringLiteral("reason")).toString()));
        item->setToolTip(t.value(QStringLiteral("capability")).toString());
        item->setData(Qt::UserRole, t.value(QStringLiteral("id")).toInt());
        item->setData(Qt::UserRole + 1, true);
        tasks_->addItem(item);
    }
    tasks_->setCurrentRow(keep >= 0 && keep < tasks_->count() ? keep : 0);
    // events (newest first), audit
    const QJsonArray events = st.value(QStringLiteral("events")).toArray();
    if (events.size() != events_->count()) {
        events_->clear();
        for (int i = int(events.size()) - 1; i >= 0; --i) {
            const QJsonObject e = events[i].toObject();
            auto *item = new QListWidgetItem(QStringLiteral("%1 s  %2").arg(e.value(QStringLiteral("t")).toDouble(), 6, 'f', 1)
                                                 .arg(e.value(QStringLiteral("text")).toString()));
            item->setForeground(sevColor(e.value(QStringLiteral("sev")).toString()));
            events_->addItem(item);
        }
    }
    audit_->clear();
    const QJsonArray audit = st.value(QStringLiteral("audit")).toArray();
    for (int i = int(audit.size()) - 1; i >= 0; --i) {
        const QJsonObject a = audit[i].toObject();
        const bool ok = a.value(QStringLiteral("allowed")).toBool();
        auto *item = new QListWidgetItem(QStringLiteral("%1 s  %2 (%3): %4%5%6").arg(a.value(QStringLiteral("t")).toDouble(), 0, 'f', 1)
                                             .arg(a.value(QStringLiteral("operator")).toString(), a.value(QStringLiteral("role")).toString(),
                                                  a.value(QStringLiteral("action")).toString(),
                                                  a.value(QStringLiteral("target")).toInt() ? QStringLiteral(" D%1").arg(a.value(QStringLiteral("target")).toInt()) : QString(),
                                                  ok ? QString() : QStringLiteral(" — REFUSED: ") + a.value(QStringLiteral("detail")).toString()));
        if (!ok) item->setForeground(theme::kHostile);
        audit_->addItem(item);
    }
    releases_->setCampaigns(st.value(QStringLiteral("campaigns")).toArray());
    pauseAct_->blockSignals(true);
    pauseAct_->setChecked(st.value(QStringLiteral("paused")).toBool());
    pauseAct_->blockSignals(false);
    const double t = st.value(QStringLiteral("t")).toDouble();
    const int secs = int(t);
    clock_->setText(QStringLiteral("T+%1:%2:%3").arg(secs / 3600, 2, 10, QLatin1Char('0'))
                        .arg(secs / 60 % 60, 2, 10, QLatin1Char('0')).arg(secs % 60, 2, 10, QLatin1Char('0')));
    int pending = 0;
    for (const QJsonValue &tv : st.value(QStringLiteral("tasks")).toArray())
        pending += tv.toObject().value(QStringLiteral("status")).toString() == QStringLiteral("pending");
    taskPlate_->setStatus(tr("%n waiting", nullptr, pending));
    taskPlate_->setVisible(pending > 0);
    tasks_->setFixedHeight(std::min(pending, 3) * 30 + 6);
    if (!events.isEmpty()) {  // the latest event, one line at the bottom of the window
        const QJsonObject e = events.last().toObject();
        statusLabel_->setText(QStringLiteral("%1 s   %2").arg(e.value(QStringLiteral("t")).toDouble(), 0, 'f', 0)
                                  .arg(e.value(QStringLiteral("text")).toString()));
        statusLabel_->setStyleSheet(QStringLiteral("color: %1;").arg(e.value(QStringLiteral("sev")).toString() == QStringLiteral("info")
                                                                          ? theme::kDim.name() : sevColor(e.value(QStringLiteral("sev")).toString()).name()));
    }
    const bool ended = st.value(QStringLiteral("done")).toBool();
    link_->setText(ended ? tr("■ MISSION ENDED") : tr("● LIVE"));
    link_->setStyleSheet(QStringLiteral("color: %1;").arg(ended ? theme::kSignal.name() : theme::kAcid.name()));
    link_->setToolTip(tr("%1 · scenario %2").arg(api_.baseUrl().authority(), scenarioName_.isEmpty() ? tr("unknown") : scenarioName_));
}

void MainWindow::updateFleet(const QJsonObject &frame, const QJsonArray &fleet) {
    QHash<int, QJsonObject> extra;
    for (const QJsonValue &v : fleet) extra.insert(v.toObject().value(QStringLiteral("node")).toInt(), v.toObject());
    const QJsonArray drones = frame.value(QStringLiteral("d")).toArray();
    fleet_->setRowCount(drones.size());
    int linked = 0, alive = 0;
    for (int r = 0; r < drones.size(); ++r) {
        const QJsonObject d = drones[r].toObject();
        const int id = d.value(QStringLiteral("id")).toInt();
        const QJsonObject x = extra.value(id);
        const bool isAlive = d.value(QStringLiteral("alive")).toInt() == 1;
        alive += isAlive;
        linked += isAlive && !d.value(QStringLiteral("hops")).isNull();
        QStringList status;
        if (!isAlive || x.value(QStringLiteral("lost")).toBool()) status << tr("LOST");
        if (d.value(QStringLiteral("liar")).toBool()) status << tr("QUARANTINED");
        if (x.value(QStringLiteral("maintenance_due")).toBool()) status << tr("SERVICE DUE");
        if (x.value(QStringLiteral("battery_low")).toBool()) status << tr("BATTERY LOW");
        const QString mode = d.value(QStringLiteral("mode")).toString();
        if (mode == QStringLiteral("rtb")) status << tr("RTB");
        if (mode == QStringLiteral("investigate")) status << tr("ORBITING");
        if (mode == QStringLiteral("goto")) status << tr("GOING TO POINT");
        if (mode == QStringLiteral("hold")) status << tr("HOLDING");
        QStringList secs;
        for (const QJsonValue &s : d.value(QStringLiteral("gsec")).toArray()) secs << QStringLiteral("S%1").arg(s.toInt());
        const QJsonValue hops = d.value(QStringLiteral("hops"));
        const int lvl = std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2);
        if (hops.isNull() && isAlive) status << tr("NO LINK");
        // one word per drone: its worst problem, or its navigation state when there is none
        const QString state = status.isEmpty() ? QString::fromLatin1(kLevel[lvl]) : status.first();
        const QStringList cells{QStringLiteral("D%1%2").arg(id).arg(d.value(QStringLiteral("lead")).toInt() && d.value(QStringLiteral("quorum")).toInt() ? QStringLiteral(" ★") : QString()),
                                state, QStringLiteral("%1%").arg(qRound(d.value(QStringLiteral("bat")).toDouble() * 100))};
        const bool bad = status.contains(tr("LOST")) || status.contains(tr("QUARANTINED")) || lvl == 2;
        const QColor stateCol = bad ? theme::kHostile : (!status.isEmpty() || lvl == 1) ? theme::kUnknown : theme::kDim;
        for (int c = 0; c < cells.size(); ++c) {
            auto *item = new QTableWidgetItem(cells[c]);
            item->setFont(c == 0 ? theme::mono(12, 500) : theme::mono(11));
            if (c == 0) item->setData(Qt::UserRole, id);
            if (c == 1) item->setForeground(stateCol);
            if (c == 2) {
                item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
                item->setForeground(theme::kDim);
            }
            if (!isAlive) item->setForeground(theme::kDim);
            fleet_->setItem(r, c, item);
        }
    }
    // keep the table's selection in step with the map's, without echoing it back
    fleet_->blockSignals(true);
    fleet_->clearSelection();
    for (int r = 0; r < fleet_->rowCount(); ++r)
        if (sel_.contains(fleet_->item(r, 0)->data(Qt::UserRole).toInt()))
            fleet_->selectionModel()->select(fleet_->model()->index(r, 0), QItemSelectionModel::Select | QItemSelectionModel::Rows);
    fleet_->blockSignals(false);
    fleet_->setFixedHeight(int(drones.size()) * 38 + 4);  // the plate fits the fleet, no empty block
    fleetPlate_->setStatus(tr("%1/%2 linked").arg(linked).arg(alive));
}

void MainWindow::sendCommand(const QString &cmd, const QJsonObject &args, bool withPoint) {
    if (sel_.isEmpty() || (withPoint && !havePicked_)) return;
    QList<int> targets(sel_.begin(), sel_.end());
    std::sort(targets.begin(), targets.end());
    // one audited command per drone; their replies are summed up in one line
    struct Tally { int left = 0, ok = 0; QStringList refused; };
    auto tally = std::make_shared<Tally>();
    tally->left = int(targets.size());
    for (int i = 0; i < targets.size(); ++i) {
        QJsonObject extra;
        if (withPoint) {
            QPointF p = picked_;
            if (cmd == QStringLiteral("goto") && targets.size() > 1) {  // spread out: no two drones on one point
                const double a = 2 * M_PI * i / targets.size();
                p += QPointF(40 * std::cos(a), 40 * std::sin(a));
            }
            extra.insert(QStringLiteral("x"), p.x());
            extra.insert(QStringLiteral("y"), p.y());
        }
        if (!args.isEmpty()) extra.insert(QStringLiteral("args"), args);
        const int target = targets[i];
        api_.command(cmd, target, extra, [this, cmd, target, tally](int status, const QJsonObject &) {
            if (status == 200) ++tally->ok;
            else tally->refused << QStringLiteral("D%1").arg(target);
            if (--tally->left > 0) return;
            cmdMsg_->show();
            cmdMsg_->setText(tally->refused.isEmpty() ? tr("%1 sent to %n drone(s)", nullptr, tally->ok).arg(cmd.toUpper())
                                                      : tr("%1 refused for %2").arg(cmd.toUpper(), tally->refused.join(QLatin1Char(' '))));
        });
    }
}

void MainWindow::setSelection(const QSet<int> &ids, bool fromFleet) {
    sel_ = ids;
    if (fromFleet) map_->setSelection(ids);
    else {
        fleet_->blockSignals(true);
        fleet_->clearSelection();
        for (int r = 0; r < fleet_->rowCount(); ++r)
            if (ids.contains(fleet_->item(r, 0)->data(Qt::UserRole).toInt()))
                fleet_->selectionModel()->select(fleet_->model()->index(r, 0), QItemSelectionModel::Select | QItemSelectionModel::Rows);
        fleet_->blockSignals(false);
    }
    cmdMsg_->hide();
    updateControls();
}

void MainWindow::fetchTerrain() {
    if (terrainFetched_ || !api_.loggedIn()) return;
    terrainFetched_ = true;
    api_.terrain([this](int status, const QJsonObject &t) {
        if (status != 200) {
            terrainFetched_ = false;
            return;
        }
        QImage img;
        img.loadFromData(QByteArray::fromBase64(t.value(QStringLiteral("png_b64")).toString().toLatin1()));
        const QJsonArray o = t.value(QStringLiteral("origin")).toArray();
        map_->setSimTerrain(img, QPointF(o[0].toDouble(), o[1].toDouble()), t.value(QStringLiteral("res_m")).toDouble(8));
    });
}

void MainWindow::askSatelliteLocation() {
    SatelliteTiles *sat = map_->satellite();
    bool ok = false;
    const QString text = QInputDialog::getText(this, tr("SATELLITE LOCATION"),
                                               tr("Latitude, longitude of the operating area's centre:"), QLineEdit::Normal,
                                               QStringLiteral("%1, %2").arg(sat->lat(), 0, 'f', 6).arg(sat->lon(), 0, 'f', 6), &ok);
    if (!ok) return;
    const QStringList parts = text.split(QLatin1Char(','));
    bool okLat = false, okLon = false;
    const double lat = parts.value(0).trimmed().toDouble(&okLat), lon = parts.value(1).trimmed().toDouble(&okLon);
    if (parts.size() != 2 || !okLat || !okLon || std::abs(lat) > 85 || std::abs(lon) > 180) {
        QMessageBox::warning(this, tr("SATELLITE LOCATION"), tr("Enter it as \"47.397971, 8.546164\"."));
        return;
    }
    sat->setAnchor(lat, lon);
    QSettings().setValue(QStringLiteral("imagery/lat"), lat);
    QSettings().setValue(QStringLiteral("imagery/lon"), lon);
    map_->setImagery(MapView::Imagery::Satellite);
}

void MainWindow::setImagery(const QString &name) {
    map_->setImagery(name == QStringLiteral("sim") ? MapView::Imagery::SimTerrain
                     : name == QStringLiteral("satellite") ? MapView::Imagery::Satellite : MapView::Imagery::None);
}

void MainWindow::decideSelectedTask(bool approve) {
    QListWidgetItem *item = tasks_->currentItem();
    if (!item) return;
    const int id = item->data(Qt::UserRole).toInt();
    api_.decideTask(id, approve, [this, id, approve](int status, const QJsonObject &) {
        cmdMsg_->show();
        cmdMsg_->setText(status == 200 ? tr("Task #%1 %2").arg(id).arg(approve ? tr("approved") : tr("rejected"))
                                       : tr("Task #%1: refused (%2)").arg(id).arg(status));
    });
}

void MainWindow::updateControls() {
    const bool in = api_.loggedIn();
    const bool canCommand = in && (api_.role() == QStringLiteral("operator") || api_.role() == QStringLiteral("commander"));
    loginAct_->setText(in ? tr("LOG OUT") : tr("LOG IN"));
    pauseAct_->setEnabled(canCommand);
    QList<int> ids(sel_.begin(), sel_.end());
    std::sort(ids.begin(), ids.end());
    QStringList names;
    for (int id : ids) names << QStringLiteral("D%1").arg(id);
    cmdPlate_->setVisible(!sel_.isEmpty());
    cmdPlate_->setTitle(tr("Command  %1").arg(names.size() > 4 ? tr("%1 drones").arg(names.size()) : names.join(QLatin1Char(' '))));
    const bool any = canCommand && !sel_.isEmpty();
    for (QPushButton *b : {rtbBtn_, resumeBtn_, holdBtn_}) b->setEnabled(any);
    for (QPushButton *b : {gotoBtn_, investigateBtn_}) b->setEnabled(any && havePicked_);
    flightBtn_->setEnabled(any && (altBox_->value() != altBox_->minimum() || speedBox_->value() != speedBox_->minimum()));
    lostBtn_->setEnabled(any && sel_.size() == 1);
    QListWidgetItem *t = tasks_->currentItem();
    const bool pending = t && t->data(Qt::UserRole + 1).toBool();
    approveBtn_->setEnabled(canCommand && pending);
    rejectBtn_->setEnabled(canCommand && pending);
    operatorAct_->setText((!in ? tr("no operator")
                            : api_.user() == api_.role() ? api_.user()
                                                         : tr("%1 / %2").arg(api_.user(), api_.role())).toUpper());
    if (!in) {
        statusLabel_->setText(backend_.running() ? tr("Backend running. Log in from the ≡ menu.") : tr("No backend. Start one from the ≡ menu."));
        link_->setText(QString());
    }
}

void MainWindow::autoDemoLogin(const QUrl &server, const QString &demoFile, const QString &role) {
    QFile f(demoFile);
    if (!f.open(QIODevice::ReadOnly)) {
        statusBar()->showMessage(tr("cannot read %1").arg(demoFile));
        return;
    }
    const QJsonObject acc = QJsonDocument::fromJson(f.readAll()).object().value(role).toObject();
    const QString secret = acc.value(QStringLiteral("totp")).toString();
    api_.setBaseUrl(server);
    api_.login(role, acc.value(QStringLiteral("password")).toString(),
               secret.isEmpty() ? QString() : totp::code(secret, QDateTime::currentSecsSinceEpoch()),
               [this](int status, const QJsonObject &r) {
                   if (status != 200) statusBar()->showMessage(tr("demo login failed: %1").arg(r.value(QStringLiteral("error")).toString()));
                   next_ = 0;
                   updateControls();
               });
}

void MainWindow::setTruthView(bool on) { truthAct_->setChecked(on); }

void MainWindow::selectDrones(const QSet<int> &ids) { setSelection(ids, true); }

void MainWindow::showTab(int index) { modes_->setCurrentIndex(index); }

void MainWindow::screenshotLater(const QString &file, int afterMs) {
    QTimer::singleShot(afterMs, this, [this, file]() {
        grab().save(file);
        QApplication::quit();
    });
}

void MainWindow::closeEvent(QCloseEvent *e) {
    if (!code_->maybeSave()) {
        e->ignore();
        return;
    }
    api_.logout();
    backend_.stop();
    e->accept();
}
