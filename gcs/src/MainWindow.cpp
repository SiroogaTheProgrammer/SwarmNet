#include "MainWindow.h"
#include <QPainter>

#include "Agent.h"
#include "Figures.h"
#include "CodeEditor.h"
#include "Terminal.h"
#include "DesignArea.h"
#include "Workspace.h"
#include "LoginDialog.h"
#include "MapView.h"
#include "Paths.h"
#include "Py.h"
#include "Imagery.h"
#include "Plate.h"
#include "Chrome.h"
#include "WindowFrame.h"
#include "LiquidGlass.h"
#include "Theme.h"
#include "ReleasePanel.h"
#include "SelfUpdatePanel.h"
#include "Totp.h"

#include <QApplication>
#include <QCoreApplication>
#include <QDateTime>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>

#include <QAction>
#include <QCloseEvent>
#include <QComboBox>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QInputDialog>
#include <QSpinBox>
#include <QProcess>
#include <QPointer>
#include <QRegularExpression>
#include <QScreen>
#include <QScrollArea>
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
#include <algorithm>

namespace {
constexpr int kTabHome = 0;
constexpr int kTabDesign = 1;
constexpr int kTabCode = 2;
constexpr int kTabOps = 3;
// Operations' pages
constexpr int kOpsLaunch = 0;
constexpr int kOpsMap = 1;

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

    // Home -> Design -> Code & Tests -> Operations. Operations flies the swarm, simulated or real:
    // a simulation is the digital twin of a real mission, so both share one launch page and one map.
    stack_ = new QStackedWidget;
    home_ = new HomeView;
    stack_->addWidget(home_);           // 0: Home
    design_ = new DesignArea;
    stack_->addWidget(design_);         // 1: Design (Models, Aero, Synth, 3D CAD, Balance, Electronics)
    code_ = new CodeEditor;
    codeArea_ = new CodeMapArea(code_);
    stack_->addWidget(codeArea_);       // 2: Code & Tests (editor · verification suite)
    auto *ops = ops_ = new LiquidTabWidget;
    launch_ = new LaunchArea;
    simulator_ = launch_->simulator();
    field_ = launch_->field();
    ops->addTab(launch_, tr("LAUNCH"));
    ops->addTab(buildOperations(), tr("MAP"));
    releases_ = new ReleasePanel(&api_);
    ops->addTab(releases_, tr("SOFTWARE ROLLOUT"));
    stack_->addWidget(ops);             // 3: Operations (launch sim or real · map · rollout · log)
    selfUpdate_ = new SelfUpdatePanel;  // lives in a dialog: ≡ → App update
    backendLog_ = new QPlainTextEdit;
    backendLog_->setReadOnly(true);
    backendLog_->setMaximumBlockCount(3000);
    // LOG: everything that scrolls lives here, off the operations screen
    events_ = new QListWidget;
    audit_ = new QListWidget;
    for (QListWidget *l : {events_, audit_}) l->setFont(theme::ui(11));
    auto *logs = new LiquidTabWidget;
    logs->addTab(events_, tr("EVENTS"));
    logs->addTab(audit_, tr("AUDIT"));
    logs->addTab(backendLog_, tr("BACKEND"));
    ops->addTab(logs, tr("LOG"));
    connect(home_, &HomeView::areaChosen, this, [this](int card) {
        if (card == 0) showTab(kTabDesign);
        else if (card == 1) showDesignTab(DesignArea::kElectronics);
        else if (card == 2) showTab(kTabCode);
        else if (card == 3) showOps(backend_.running() ? kOpsMap : kOpsLaunch);
    });
    connect(launch_, &LaunchArea::startLive, this, [this](const QString &scenario, double speed) {
        startBackend(scenario, speed);
        showOps(kOpsMap);
    });
    connect(launch_, &LaunchArea::stopLive, this, [this]() { backend_.stop(); });
    connect(design_, &DesignArea::editFile, this, [this](const QString &path) {
        showTab(kTabCode);
        code_->openFile(path);
    });
    connect(design_, &DesignArea::fleetChanged, this, [this](int models, int units) {
        home_->setStatus(0, tr("%n model(s) · ", nullptr, models) + tr("%n unit(s)", nullptr, units));
        field_->refresh();
    });
    home_->setStatus(1, tr("power tree · pinout · 3D harness · KiCad"));
    home_->setStatus(2, tr("core · extensions · pytest · lint"));
    home_->setStatus(3, tr("simulated or real"));
    home_->setFooter(tr("SwarmNet Ground Control %1  ·  %2").arg(QStringLiteral(GCS_VERSION), paths::repoRoot()));
    // areas above, the terminal below; the window and every tabbed area size from the page shown
    theme::sizeToCurrentPage(stack_);
    theme::sizeToCurrentPage(ops->findChild<QStackedWidget *>());
    theme::sizeToCurrentPage(logs->findChild<QStackedWidget *>());
    auto *areas = areas_ = new QWidget;
    areas->setObjectName(QStringLiteral("areas"));
    auto *al = new QVBoxLayout(areas);
    al->setContentsMargins(14, 12, 14, 8);
    al->addWidget(stack_);
    terminal_ = new Terminal;
    auto *split = new QSplitter(Qt::Vertical);
    split->setObjectName(QStringLiteral("window"));
    split->addWidget(areas);
    split->addWidget(terminal_);
    split->setStretchFactor(0, 1);
    split->setCollapsible(0, false);
    split->setCollapsible(1, false);
    split->setSizes({700, 200});
    buildToolbar();
    // the floating glass rail on the left, then the chip strip over the areas and the console,
    // all resting on the smooth animated LiquidBackdrop
    backdrop_ = new LiquidBackdrop;
    auto *cl = new QHBoxLayout(backdrop_);
    cl->setContentsMargins(0, 0, 0, 0);
    cl->setSpacing(0);
    cl->addWidget(rail_);
    auto *colW = new QWidget;
    colW->setObjectName(QStringLiteral("window"));
    auto *col = new QVBoxLayout(colW);
    col->setContentsMargins(0, 0, 0, 0);
    col->setSpacing(0);
    col->addWidget(strip_);
    col->addWidget(split, 1);
    cl->addWidget(colW, 1);
    setCentralWidget(backdrop_);
    statusLabel_ = new QLabel;  // the latest event; shown in the terminal's header
    setupTerminal();
    connect(&backend_, &BackendProcess::output, backendLog_, &QPlainTextEdit::appendPlainText);
    connect(&backend_, &BackendProcess::ready, this, [this](const QUrl &url) {
        api_.setBaseUrl(url);
        terminal_->print(tr("backend ready on %1: log in").arg(url.toString()), theme::kDim);
        showLogin();
    });
    connect(&backend_, &BackendProcess::stopped, this, [this](int code) {
        backendLog_->appendPlainText(tr("backend exited (%1)").arg(code));
        updateControls();
    });
    connect(code_, &CodeEditor::restartBackendRequested, this, [this]() { startBackend(simulator_->scenario(), simulator_->speed()); });
    connect(releases_, &ReleasePanel::keyCreated, this, [this]() {
        if (backend_.running() && QMessageBox::question(this, tr("Release key"), tr("Restart the backend now so the "
                                                                                  "drones trust the new key?")) == QMessageBox::Yes)
            startBackend(simulator_->scenario(), simulator_->speed());
    });
    connect(selfUpdate_, &SelfUpdatePanel::aboutToRestart, this, [this]() { backend_.stop(); });
    connect(&api_, &ApiClient::sessionExpired, this, [this]() {
        terminal_->print(tr("session expired: log in again"), theme::kWarn);
        updateControls();
    });
    connect(&poll_, &QTimer::timeout, this, &MainWindow::poll);
    poll_.start(500);
    map_->setCursor(theme::mapCrosshair());
    // open at a size that fits the screen (HiDPI laptops have ~1500x900 logical pixels)
    const QRect avail = screen() ? screen()->availableGeometry() : QRect(0, 0, 1500, 900);
    resize(std::min(1500, int(avail.width() * 0.92)), std::min(920, int(avail.height() * 0.9)));
    setImagery(QSettings().value(QStringLiteral("imagery"), QStringLiteral("none")).toString());
    updateControls();
    setUiMode(QSettings().value(QStringLiteral("ui/terminal"), true).toBool());
    bootConsole();
}

void MainWindow::buildToolbar() {
    // floating liquid-glass chip strip along the top; areas are switched from the icon rail
    auto *strip = strip_ = new GlassStrip;
    strip->setObjectName(QStringLiteral("strip"));
    auto *lay = new QHBoxLayout(strip);
    lay->setContentsMargins(20, 8, 24, 2);
    lay->setSpacing(6);
    chips_ = new ChipBar;
    rail_ = new IconRail;
    rail_->setLogoTip(tr("Home (Ctrl+0)"));  // the logo opens Home; the rail lists the areas
    rail_->addArea(theme::Icon::Design, tr("Design & Electronics (Ctrl+1)"));
    rail_->addArea(theme::Icon::Code, tr("Code & Tests (Ctrl+2)"));
    rail_->addArea(theme::Icon::Operations, tr("Operations: simulated or real (Ctrl+3)"));
    rail_->addTool(theme::Icon::Menu, tr("Session, view and simulator"));
    rail_->addTool(theme::Icon::Console, tr("Full-screen console (F2)"));
    modes_ = new QTabBar;
    modes_->setObjectName(QStringLiteral("modes"));
    modes_->setDrawBase(false);
    modes_->setExpanding(false);
    modes_->addTab(QStringLiteral("⌂ HOME"));
    modes_->addTab(tr("DESIGN"));
    modes_->addTab(tr("CODE & TESTS"));
    modes_->addTab(tr("OPERATIONS"));
    modes_->setUsesScrollButtons(true);  // a narrow window scrolls the tabs instead of refusing to shrink
    modes_->setElideMode(Qt::ElideNone);
    connect(modes_, &QTabBar::currentChanged, stack_, &QStackedWidget::setCurrentIndex);
    modes_->hide();  // kept as the one source of the current area; the rail shows it
    connect(modes_, &QTabBar::currentChanged, this, [this](int i) {
        rail_->setCurrent(i - 1);  // the rail starts at Design
        chips_->setTitle(i == 0 ? tr("HOME") : modes_->tabText(i));
    });
    connect(rail_, &IconRail::areaChosen, this, [this](int i) { showTab(i + 1); });
    connect(rail_, &IconRail::homeClicked, this, [this]() { showTab(kTabHome); });
    chips_->setTitle(tr("HOME"));

    // everything that is not an operation lives in one menu; the strip keeps only what you use
    auto act = [&](const QString &text, auto slot, bool checkable, const QKeySequence &key) {
        auto *a = new QAction(text, this);
        a->setCheckable(checkable);
        a->setShortcut(key);
        connect(a, checkable ? &QAction::toggled : &QAction::triggered, this, slot);
        addAction(a);  // shortcuts work while the menu is closed
        return a;
    };
    truthAct_ = act(tr("Truth view"), [this](bool on) { map_->setTruth(on); }, true, QKeySequence(Qt::Key_T));
    sweepAct_ = act(tr("Radar sweep"), [this](bool on) { map_->setSweep(on); }, true, QKeySequence(Qt::Key_S));
    sweepAct_->setChecked(QSettings().value(QStringLiteral("sweep"), true).toBool());
    connect(sweepAct_, &QAction::toggled, this, [](bool on) { QSettings().setValue(QStringLiteral("sweep"), on); });
    const bool savedReduce = theme::reducedMotion() || QSettings().value(QStringLiteral("ui/reduceMotion"), false).toBool();
    theme::setReducedMotion(savedReduce);
    reduceMotionAct_ = act(tr("Reduce motion"), [this](bool on) { setReducedMotion(on); }, true, QKeySequence());
    reduceMotionAct_->blockSignals(true);
    reduceMotionAct_->setChecked(savedReduce);
    reduceMotionAct_->blockSignals(false);
    pauseAct_ = act(tr("Pause"), [this](bool on) { api_.pause(on, nullptr); }, true, QKeySequence(Qt::Key_Space));
    loginAct_ = act(tr("Log in"), [this]() {
        if (api_.loggedIn()) {
            api_.logout();
            updateControls();
        } else {
            showLogin();
        }
    }, false, QKeySequence());
    logoutAct_ = loginAct_;

    auto *menu = menu_ = new QMenu(this);
    operatorAct_ = menu->addAction(QString());
    operatorAct_->setEnabled(false);
    menu->addAction(loginAct_);
    menu->addSeparator();
    menu->addAction(truthAct_);
    menu->addAction(sweepAct_);
    menu->addAction(reduceMotionAct_);
    connect(menu->addAction(tr("Satellite location…")), &QAction::triggered, this, &MainWindow::askSatelliteLocation);
    menu->addSeparator();
    auto *appUpdate = menu->addAction(tr("App update…"));
    connect(appUpdate, &QAction::triggered, this, [this]() {
        if (!updateDialog_) {
            updateDialog_ = new QDialog(this);
            updateDialog_->setWindowTitle(tr("APP UPDATE"));
            auto *l = new QVBoxLayout(updateDialog_);
            l->addWidget(selfUpdate_);
            updateDialog_->resize(1000, 640);
        }
        updateDialog_->show();
        updateDialog_->raise();
    });
    for (int i = 0; i <= kTabOps; ++i) {  // Ctrl+0 home, Ctrl+1..3 the areas, Home key home
        auto *go = new QAction(this);
        go->setShortcut(QKeySequence(Qt::CTRL | Qt::Key(Qt::Key_0 + i)));
        connect(go, &QAction::triggered, this, [this, i]() { showTab(i); });
        addAction(go);
    }
    auto *home = new QAction(this);
    home->setShortcut(QKeySequence(Qt::Key_Home));
    connect(home, &QAction::triggered, this, [this]() { showTab(0); });
    addAction(home);

    lay->addWidget(modes_);
    lay->addWidget(chips_, 1);
    link_ = new QLabel;  // the link state is a chip; the label keeps its tooltip and text for tests
    link_->hide();
    lay->addWidget(link_);
    auto *pauseBtn = new QToolButton;
    pauseAct_->setIcon(theme::icon(theme::Icon::Pause, 16));
    pauseBtn->setDefaultAction(pauseAct_);
    pauseBtn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    pauseBtn->setToolTip(tr("Pause the mission (Space)"));
    pauseBtn->setFocusPolicy(Qt::NoFocus);
    lay->addWidget(pauseBtn);
    if (frame::customFrame()) {  // the strip is the title bar: no system bar above it
        setWindowFlag(Qt::FramelessWindowHint, true);
        lay->addSpacing(10);
        lay->addWidget(new WindowButtons);
        QList<QWidget *> drag{strip, chips_};
        // full-screen console mode hides the strip: the console header carries the buttons then
        if (auto *head = terminal_->findChild<QWidget *>(QStringLiteral("terminalHead"))) {
            if (auto *hl = qobject_cast<QHBoxLayout *>(head->layout())) {
                termButtons_ = new WindowButtons;
                hl->addSpacing(8);
                hl->addWidget(termButtons_);
                drag << head;
            }
        }
        new WindowFrame(this, drag);
    }
    connect(rail_, &IconRail::toolClicked, this, [this](int tool) {
        if (tool == 1) setUiMode(true);
        else menu_->popup(rail_->mapToGlobal(rail_->toolRect(0).topRight() + QPoint(10, -menu_->sizeHint().height() + 40)));
    });
    strip->setFixedHeight(60);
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
    auto *params = new QWidget;
    params->setLayout(cg);
    params->setVisible(QSettings().value(QStringLiteral("ops/params"), false).toBool());
    auto *paramsBtn = new QPushButton(params->isVisible() ? tr("▾ PARAMETERS") : tr("▸ PARAMETERS"));
    paramsBtn->setObjectName(QStringLiteral("segment"));
    paramsBtn->setToolTip(tr("Exact point, altitude, speed and orbit. Or type them: goto D11 900 900 alt 80"));
    connect(paramsBtn, &QPushButton::clicked, this, [params, paramsBtn]() {
        params->setVisible(!params->isVisible());
        paramsBtn->setText(params->isVisible() ? tr("▾ PARAMETERS") : tr("▸ PARAMETERS"));
        QSettings().setValue(QStringLiteral("ops/params"), params->isVisible());
    });
    cmdPlate_->body()->addLayout(buttons);
    cmdPlate_->body()->addWidget(paramsBtn, 0, Qt::AlignLeft);
    cmdPlate_->body()->addWidget(params);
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

    fleet_->setObjectName(QStringLiteral("glassTable"));
    fleet_->viewport()->setAutoFillBackground(false);

    // the map fills the stage; the panels float over it as frosted glass: the mission card and the
    // assistant on the left, the fleet and what needs the operator on the right
    auto *stage = new QWidget;
    auto *grid = new QGridLayout(stage);
    grid->setContentsMargins(0, 0, 0, 0);
    grid->addWidget(map_, 0, 0);
    map_->setGlassSource(true);

    auto *left = new QWidget;
    left->setAttribute(Qt::WA_TranslucentBackground);
    auto *ll = new QVBoxLayout(left);
    ll->setContentsMargins(14, 14, 0, 14);
    ll->setSpacing(10);
    mission_ = new MissionCard;
    mission_->setFixedWidth(290);
    assistant_ = new AssistantPanel;
    assistant_->setFixedWidth(290);
    connect(assistant_, &AssistantPanel::openRequested, this, [this]() { setUiMode(true); });
    ll->addWidget(mission_);
    ll->addWidget(assistant_);
    grid->addWidget(left, 0, 0, Qt::AlignTop | Qt::AlignLeft);

    auto *right = new QWidget;
    right->setAttribute(Qt::WA_TranslucentBackground);
    auto *rl = new QVBoxLayout(right);
    rl->setContentsMargins(0, 0, 0, 0);
    rl->setSpacing(10);
    rl->addWidget(fleetPlate_);
    rl->addWidget(cmdPlate_);
    rl->addWidget(taskPlate_);
    auto *rightScroll = new QScrollArea;  // a short window scrolls the column instead of clipping it
    rightScroll->setObjectName(QStringLiteral("glassColumn"));
    rightScroll->setWidget(right);
    rightScroll->setWidgetResizable(true);
    rightScroll->setFrameShape(QFrame::NoFrame);
    rightScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    rightScroll->viewport()->setAutoFillBackground(false);
    rightScroll->setFixedWidth(372);
    grid->addWidget(rightScroll, 0, 0, Qt::AlignTop | Qt::AlignRight);
    grid->setAlignment(rightScroll, Qt::AlignTop | Qt::AlignRight);
    // the column is only as tall as its panels, so the map takes the clicks below it
    struct Follow : QObject {
        QScrollArea *sa;
        QWidget *inner, *stage, *left;
        MapView *map;
        Follow(QScrollArea *s, QWidget *i, QWidget *st, QWidget *l, MapView *m) : QObject(st), sa(s), inner(i), stage(st), left(l), map(m) {}
        bool eventFilter(QObject *o, QEvent *e) override {
            if (e->type() == QEvent::LayoutRequest || e->type() == QEvent::Resize || e->type() == QEvent::Show ||
                e->type() == QEvent::Hide) {
                const int want = inner->sizeHint().height();
                sa->setFixedHeight(std::max(80, std::min(want, stage->height() - 28)));
                const bool wide = stage->width() > 1240;  // a narrow window keeps the map
                if (left->isVisibleTo(stage) != wide) left->setVisible(wide);
                map->setInsets(QMargins(wide ? 318 : 0, 48, 386, 60));
            }
            return QObject::eventFilter(o, e);
        }
    };
    auto *follow = new Follow(rightScroll, right, stage, left, map_);
    right->installEventFilter(follow);
    stage->installEventFilter(follow);
    for (QWidget *w : {static_cast<QWidget *>(fleetPlate_), static_cast<QWidget *>(cmdPlate_), static_cast<QWidget *>(taskPlate_)})
        w->installEventFilter(follow);
    auto *wrap = new QWidget;
    auto *wl = new QVBoxLayout(wrap);
    wl->setContentsMargins(0, 0, 0, 0);
    wl->addWidget(stage);
    // keep the outer frame of the stage at the right margin
    grid->setContentsMargins(0, 0, 0, 0);
    rightScroll->setContentsMargins(0, 0, 0, 0);
    rightScroll->setStyleSheet(QStringLiteral("QScrollArea#glassColumn { background: transparent; margin: 0; }"));
    right->setContentsMargins(0, 14, 14, 0);
    return wrap;
}

void MainWindow::startBackend(const QString &scenario, double speed) {
    if (scenario.isEmpty()) return;
    api_.logout();
    next_ = 0;
    backendLog_->clear();
    backend_.start(scenario, 8766, speed);
    terminal_->print(tr("starting %1 at %2×…").arg(scenario).arg(speed), theme::kDim);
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
            terminal_->setEvent(tr("backend unreachable (%1)").arg(status ? QString::number(status) : st.value(QStringLiteral("error")).toString()), theme::kSignal);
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
        lastMeta_ = st.value(QStringLiteral("meta")).toObject();
        lastStatic_ = st.value(QStringLiteral("static")).toObject();
        if (liveMap_) liveMap_->setStatic(lastMeta_, lastStatic_);
        droneModel_.clear();
        for (const QJsonValue &v : st.value(QStringLiteral("static")).toObject().value(QStringLiteral("drones")).toArray()) {
            const QJsonObject o = v.toObject();
            const QString unit = o.value(QStringLiteral("unit")).toString(), model = o.value(QStringLiteral("model")).toString();
            const QString label = !unit.isEmpty() ? unit : model.section(QLatin1Char(' '), 0, 0);
            if (label != QStringLiteral("multirotor") && !label.isEmpty()) droneModel_.insert(o.value(QStringLiteral("id")).toInt(), label);
        }
        terrainFetched_ = false;  // a new run may have a new world
        fetchTerrain();  // the map's contours come from the simulator's own terrain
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
    terminal_->setClock(QStringLiteral("T+%1:%2:%3").arg(secs / 3600, 2, 10, QLatin1Char('0'))
                        .arg(secs / 60 % 60, 2, 10, QLatin1Char('0')).arg(secs % 60, 2, 10, QLatin1Char('0')));
    int pending = 0;
    for (const QJsonValue &tv : st.value(QStringLiteral("tasks")).toArray())
        pending += tv.toObject().value(QStringLiteral("status")).toString() == QStringLiteral("pending");
    taskPlate_->setStatus(tr("%n waiting", nullptr, pending));
    taskPlate_->setVisible(pending > 0);
    tasks_->setFixedHeight(std::min(pending, 3) * 30 + 6);
    if (!events.isEmpty()) {  // the latest event in the terminal header; warnings also scroll by in it
        const QJsonObject e = events.last().toObject();
        const QString sev = e.value(QStringLiteral("sev")).toString();
        terminal_->setEvent(QStringLiteral("%1 s  %2").arg(e.value(QStringLiteral("t")).toDouble(), 0, 'f', 0).arg(e.value(QStringLiteral("text")).toString()),
                            sev == QStringLiteral("info") ? theme::kDim : sevColor(sev));
        if (eventsPrinted_ > events.size()) eventsPrinted_ = 0;  // a new run
        for (qsizetype i = eventsPrinted_; i < events.size(); ++i) {
            const QJsonObject ev = events[i].toObject();
            const QString s = ev.value(QStringLiteral("sev")).toString();
            if (s != QStringLiteral("info") || ev.value(QStringLiteral("type")).toString() == QStringLiteral("operator"))
                terminal_->print(QStringLiteral("  %1 s  %2").arg(ev.value(QStringLiteral("t")).toDouble(), 6, 'f', 0).arg(ev.value(QStringLiteral("text")).toString()),
                                 s == QStringLiteral("info") ? theme::kDim : sevColor(s));
        }
        eventsPrinted_ = events.size();
    }
    if (!frames.isEmpty()) {
        lastFrame_ = frames.last().toObject();
        if (liveMap_) liveMap_->setFrame(lastFrame_);
    }
    lastTasks_ = st.value(QStringLiteral("tasks")).toArray();
    lastState_ = st;
    if (liveTable_) {  // `watch status`
        QList<FleetTable::Row> rows;
        static const char *kNav[] = {"NOMINAL", "DEGRADED", "LOST"};
        for (const QJsonValue &v : lastFrame_.value(QStringLiteral("d")).toArray()) {
            const QJsonObject d = v.toObject();
            const int lvl = std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2);
            const bool up = d.value(QStringLiteral("alive")).toInt();
            rows.append({d.value(QStringLiteral("id")).toInt(), droneModel_.value(d.value(QStringLiteral("id")).toInt(), QStringLiteral("—")),
                         up ? QString::fromLatin1(kNav[lvl]) : QStringLiteral("DOWN"), d.value(QStringLiteral("mode")).toString().toUpper(),
                         d.value(QStringLiteral("air")).toString().toUpper(), d.value(QStringLiteral("bat")).toDouble(),
                         d.value(QStringLiteral("hops")).isNull() ? -1 : d.value(QStringLiteral("hops")).toInt(),
                         d.value(QStringLiteral("ex")).toDouble(), d.value(QStringLiteral("ey")).toDouble(), up, up ? lvl : 2});
        }
        liveTable_->setRows(rows, tr("WATCH · %1 · T+%2 S · ESC STOPS").arg(scenarioName_.toUpper()).arg(st.value(QStringLiteral("t")).toDouble(), 0, 'f', 0));
    }
    const bool ended = st.value(QStringLiteral("done")).toBool();
    link_->setText(ended ? tr("■ MISSION ENDED") : tr("● LIVE"));
    link_->setStyleSheet(QStringLiteral("color: %1;").arg(ended ? theme::kSignal.name() : theme::kAcid.name()));
    link_->setToolTip(tr("%1 · scenario %2").arg(api_.baseUrl().authority(), scenarioName_.isEmpty() ? tr("unknown") : scenarioName_));
    updateOverlay();
}

void MainWindow::updateOverlay() {
    if (!mission_) return;
    const QJsonObject &st = lastState_;
    const bool ended = st.value(QStringLiteral("done")).toBool(), paused = st.value(QStringLiteral("paused")).toBool();
    const QString phase = ended ? tr("ENDED") : paused ? tr("PAUSED") : tr("LIVE");
    const QColor phaseCol = ended ? theme::kSignal : paused ? theme::kWarn : theme::kAcid;
    const double t = st.value(QStringLiteral("t")).toDouble(), duration = lastMeta_.value(QStringLiteral("duration")).toDouble();
    auto clock = [](double s) {
        const int n = int(s);
        return QStringLiteral("T+%1:%2:%3").arg(n / 3600, 2, 10, QLatin1Char('0')).arg(n / 60 % 60, 2, 10, QLatin1Char('0')).arg(n % 60, 2, 10, QLatin1Char('0'));
    };
    int alive = 0, total = 0, degraded = 0, threats = 0, tracks = 0;
    for (const QJsonValue &v : lastFrame_.value(QStringLiteral("d")).toArray()) {
        const QJsonObject d = v.toObject();
        ++total;
        if (d.value(QStringLiteral("alive")).toInt() == 1) {
            ++alive;
            degraded += d.value(QStringLiteral("lvl")).toInt() > 0;
        }
    }
    for (const QJsonValue &v : lastFrame_.value(QStringLiteral("est")).toArray())
        (v.toObject().value(QStringLiteral("kind")).toString() == QStringLiteral("uav.track") ? tracks : threats)++;
    int pending = 0;
    for (const QJsonValue &tv : lastTasks_) pending += tv.toObject().value(QStringLiteral("status")).toString() == QStringLiteral("pending");
    const bool live = api_.loggedIn() && !lastMeta_.isEmpty();
    mission_->setMission(scenarioName_.isEmpty() ? QString() : scenarioName_.section(QLatin1Char('/'), -1).replace(QLatin1Char('_'), QLatin1Char(' ')),
                         live ? phase : tr("OFFLINE"), live ? phaseCol : theme::kDim);
    using Row = std::tuple<QString, QString, QColor>;
    QList<Row> rows;
    if (live) {
        rows << Row{tr("Mission time"), duration > 0 ? QStringLiteral("%1 / %2 s").arg(clock(t)).arg(int(duration)) : clock(t), theme::kBone}
             << Row{tr("Drones up"), QStringLiteral("%1 / %2").arg(alive).arg(total), alive == total ? theme::kBone : theme::kWarn}
             << Row{tr("Navigation degraded"), QString::number(degraded), degraded ? theme::kWarn : theme::kBone}
             << Row{tr("Threats · tracks"), QStringLiteral("%1 · %2").arg(threats).arg(tracks), threats + tracks ? theme::kSignal : theme::kBone}
             << Row{tr("Waiting for you"), QString::number(pending), pending ? theme::kAcid : theme::kBone};
    } else {
        rows << Row{tr("Link"), tr("not logged in"), theme::kDim};
    }
    mission_->setRows(rows);
    assistant_->setBrief(lastMeta_.value(QStringLiteral("description")).toString());
    // insights: the latest events worth reading, newest first
    QList<Row> insights;
    QList<QPair<double, QColor>> ticks;
    const QJsonArray events = st.value(QStringLiteral("events")).toArray();
    for (const QJsonValue &v : events) {
        const QJsonObject e = v.toObject();
        const QString sev = e.value(QStringLiteral("sev")).toString();
        if (sev != QStringLiteral("info")) ticks.append({e.value(QStringLiteral("t")).toDouble(), sevColor(sev)});
    }
    for (int i = int(events.size()) - 1; i >= 0 && insights.size() < 3; --i) {
        const QJsonObject e = events[i].toObject();
        const QString sev = e.value(QStringLiteral("sev")).toString();
        if (sev == QStringLiteral("info") && e.value(QStringLiteral("type")).toString() != QStringLiteral("operator")) continue;
        const int s = int(e.value(QStringLiteral("t")).toDouble());
        insights.append(Row{QStringLiteral("%1:%2").arg(s / 60, 2, 10, QLatin1Char('0')).arg(s % 60, 2, 10, QLatin1Char('0')),
                            e.value(QStringLiteral("text")).toString(), sev == QStringLiteral("info") ? theme::kAcid : sevColor(sev)});
    }
    assistant_->setInsights(insights);
    map_->setTimeline(t, duration, ticks);
    if (liveMap_) liveMap_->setTimeline(t, duration, ticks);
    QList<std::tuple<QString, QString, QColor>> chips;
    if (live) {
        chips << std::tuple<QString, QString, QColor>{tr("Mission"), phase, phaseCol}
              << std::tuple<QString, QString, QColor>{tr("Clock"), clock(t), theme::kBone}
              << std::tuple<QString, QString, QColor>{tr("Link"), api_.baseUrl().authority(), theme::kBone};
    } else {
        chips << std::tuple<QString, QString, QColor>{tr("Link"), tr("offline"), theme::kDim};
    }
    chips_->setChips(chips);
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
        if (d.value(QStringLiteral("air")).toString() == QStringLiteral("transition")) status << tr("TRANSITION");
        QStringList secs;
        for (const QJsonValue &s : d.value(QStringLiteral("gsec")).toArray()) secs << QStringLiteral("S%1").arg(s.toInt());
        const QJsonValue hops = d.value(QStringLiteral("hops"));
        const int lvl = std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2);
        if (hops.isNull() && isAlive) status << tr("NO LINK");
        // one word per drone: its worst problem, or its navigation state when there is none
        const QString state = status.isEmpty() ? QString::fromLatin1(kLevel[lvl]) : status.first();
        const QString model = droneModel_.value(id);
        const QStringList cells{QStringLiteral("D%1%2%3").arg(id).arg(d.value(QStringLiteral("lead")).toInt() && d.value(QStringLiteral("quorum")).toInt() ? QStringLiteral(" ★") : QString(),
                                                                  model.isEmpty() ? QString() : QStringLiteral("  ") + model),
                                state, QStringLiteral("%1%").arg(qRound(d.value(QStringLiteral("bat")).toDouble() * 100))};
        const bool bad = status.contains(tr("LOST")) || status.contains(tr("QUARANTINED")) || lvl == 2;
        const QColor stateCol = bad ? theme::kHostile : (!status.isEmpty() || lvl == 1) ? theme::kUnknown : theme::kDim;
        for (int c = 0; c < cells.size(); ++c) {
            auto *item = new QTableWidgetItem(cells[c]);
            item->setFont(c == 0 ? theme::ui(12, 500) : theme::ui(11));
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
    commandDrones(cmd, targets, withPoint ? &picked_ : nullptr, args, [this](const QString &out) {
        cmdMsg_->show();
        cmdMsg_->setText(out);
        terminal_->print(out, theme::kDim);
    });
}

void MainWindow::commandDrones(const QString &cmd, const QList<int> &targets, const QPointF *point, const QJsonObject &args,
                               std::function<void(QString)> done) {
    // one audited command per drone (GroundStation.command checks the role); replies summed in one line
    struct Tally { int left = 0, ok = 0; QStringList refused; };
    auto tally = std::make_shared<Tally>();
    tally->left = int(targets.size());
    const QPointF centre = point ? *point : QPointF();
    for (int i = 0; i < targets.size(); ++i) {
        QJsonObject extra;
        if (point) {
            QPointF p = centre;
            if (cmd == QStringLiteral("goto") && targets.size() > 1) {  // spread out: no two drones on one point
                const double a = 2 * M_PI * i / targets.size();
                p += QPointF(40 * std::cos(a), 40 * std::sin(a));
            }
            extra.insert(QStringLiteral("x"), p.x());
            extra.insert(QStringLiteral("y"), p.y());
        }
        if (!args.isEmpty()) extra.insert(QStringLiteral("args"), args);
        const int target = targets[i];
        api_.command(cmd, target, extra, [cmd, target, tally, done](int status, const QJsonObject &r) {
            if (status == 200) ++tally->ok;
            else tally->refused << QStringLiteral("D%1 (%2)").arg(target).arg(r.value(QStringLiteral("error")).toString(QString::number(status)));
            if (--tally->left > 0) return;
            done(tally->refused.isEmpty() ? QObject::tr("%1 sent to %n drone(s)", nullptr, tally->ok).arg(cmd.toUpper())
                                          : QObject::tr("%1 refused for %2").arg(cmd.toUpper(), tally->refused.join(QStringLiteral(", "))));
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
        if (liveMap_) liveMap_->shareTerrain(*map_);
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
        terminal_->setEvent(backend_.running() ? tr("backend running: type login") : tr("no backend: type sim list, then sim start <name>"), theme::kDim);
        link_->setText(QString());
    }
    updateOverlay();
}

void MainWindow::autoDemoLogin(const QUrl &server, const QString &demoFile, const QString &role) {
    QFile f(demoFile);
    if (!f.open(QIODevice::ReadOnly)) {
        terminal_->print(tr("cannot read %1").arg(demoFile), theme::kSignal);
        return;
    }
    const QJsonObject acc = QJsonDocument::fromJson(f.readAll()).object().value(role).toObject();
    const QString secret = acc.value(QStringLiteral("totp")).toString();
    api_.setBaseUrl(server);
    api_.login(role, acc.value(QStringLiteral("password")).toString(),
               secret.isEmpty() ? QString() : totp::code(secret, QDateTime::currentSecsSinceEpoch()),
               [this](int status, const QJsonObject &r) {
                   if (status != 200) terminal_->print(tr("demo login failed: %1").arg(r.value(QStringLiteral("error")).toString()), theme::kSignal);
                   next_ = 0;
                   updateControls();
               });
}

void MainWindow::setTruthView(bool on) { truthAct_->setChecked(on); }

void MainWindow::selectDrones(const QSet<int> &ids) { setSelection(ids, true); }

void MainWindow::showTab(int index) {
    const int clamped = std::clamp(index, 0, modes_->count() - 1);
    modes_->setCurrentIndex(clamped);
    if (clamped == kTabHome) home_->setFocus();
}

QString MainWindow::layoutReport() const {
    QStringList out{QStringLiteral("strip %1").arg(strip_->minimumSizeHint().width())};
    for (int i = 0; i < stack_->count(); ++i) {
        QWidget *w = stack_->widget(i);
        out << QStringLiteral("page%1 %2x%3").arg(i).arg(w->minimumSizeHint().width()).arg(w->minimumSizeHint().height());
    }
    return out.join(QStringLiteral(", "));
}

void MainWindow::showOps(int page) {
    showTab(kTabOps);
    ops_->setCurrentIndex(page);
}

void MainWindow::showDesignTab(int index) {
    showTab(kTabDesign);
    design_->showTab(index);
}

void MainWindow::analyse(const QString &codename) {
    showTab(kTabDesign);
    design_->analyseModel(codename);
}

void MainWindow::synthesize(const QString &cliArgs) {
    showDesignTab(DesignArea::kSynth);
    design_->runSynthArgs(cliArgs);
}

void MainWindow::openCad(const QString &codename) {
    showTab(kTabDesign);
    design_->openCad(codename);
}

void MainWindow::openAirfoil(const QString &path) {
    showTab(kTabDesign);
    design_->openAirfoil(path);
}

void MainWindow::setReducedMotion(bool on, bool persist) {
    theme::setReducedMotion(on);
    if (persist) QSettings().setValue(QStringLiteral("ui/reduceMotion"), on);
    if (reduceMotionAct_ && reduceMotionAct_->isChecked() != on) {
        reduceMotionAct_->blockSignals(true);
        reduceMotionAct_->setChecked(on);
        reduceMotionAct_->blockSignals(false);
    }
    if (backdrop_) backdrop_->syncMotionState();
}

void MainWindow::screenshotLater(const QString &file, int afterMs) {
    QTimer::singleShot(afterMs, this, [this, file]() {
        grab().save(file);
        quittingForScreenshot_ = true;
        poll_.stop();
        backend_.stop();
        QCoreApplication::exit(0);
    });
}

void MainWindow::closeEvent(QCloseEvent *e) {
    if (!quittingForScreenshot_ && !code_->maybeSave()) {
        e->ignore();
        return;
    }
    api_.logout();
    backend_.stop();
    e->accept();
}

// ================================================================ terminal and agent
namespace {
// commands that act on the world: from the agent they wait for the operator's y/n
const QStringList kActing = {QStringLiteral("goto"), QStringLiteral("orbit"), QStringLiteral("hold"), QStringLiteral("rtb"),
                             QStringLiteral("resume"), QStringLiteral("flight"), QStringLiteral("lost"), QStringLiteral("approve"),
                             QStringLiteral("reject"), QStringLiteral("pause"), QStringLiteral("unpause"), QStringLiteral("test"),
                             QStringLiteral("login"), QStringLiteral("logout"), QStringLiteral("synth"), QStringLiteral("build"),
                             QStringLiteral("airfoil")};  // airfoil writes files
const char *kHelp =
    "AREAS      area home|design|electronics|code|test|ops; sim and field open the launch page (also: go …)\n"
    "SWARM      status · tasks · select D11,D12|all|none\n"
    "           goto  <ids> <east> <north> [alt A]                   fly there and stay (wings loiter)\n"
    "           orbit <ids> <east> <north> [r R] [for S] [alt A]     circle a point, then resume\n"
    "           hold <ids> · rtb <ids> · resume <ids> · lost <id>\n"
    "           flight <ids> [speed V] [alt A]                       cruise speed / altitude from now on\n"
    "           approve <task> · reject <task> · pause · unpause\n"
    "           ids: D11,D12 · 11,12 · sel (map selection) · all\n"
    "SIMULATOR  sim list · sim start <name> [speed X] · sim stop\n"
    "TESTS      test pytest|scenarios|fleet|lint\n"
    "DESIGN     models · units · log <TAIL> · history <CODE> · analyse <CODE> [rev N]\n"
    "           balance <CODE|file.toml> [rev N] [target PCT] · flighttest <CODE|file.toml> · cad <CODE>\n"
    "           fly <CODE> [maneuver M] [turbulence none|light|moderate|severe] [speed V] [rev N]  6-DOF\n"
    "           gear <CODE> [tricycle|taildragger|none] [rev N]   check the landing gear, or lay one out\n"
    "           configure <CODE> [add htail|fin|vtail|canard|winglets] [remove N] [margin PCT] [vh X] [vv Y]\n"
    "           tune <CODE> [endurance|range|glide|stall] [rev N]   optimise span, chord, stab, battery station\n"
    "           mission <CODE> [hold|clear] [rev N]   its requirements, met or missed; hold: to today's figures\n"
    "           loads <CODE> [g N] [rev N]   wing shear, bending, torsion and the spar's margin\n"
    "           replay                     the last manoeuvre flown, on the 3D model\n"
    "           electronics <CODE|file.toml> [rev N] [autopilot ardupilot|px4] [redundancy auto|minimal|standard|dual] [export]\n"
    "           synth family <fam> payload <kg> endurance <min> [write CODE]\n"
    "           build config <cfg> code <CODE> span <m> [payload kg] [battery wh] [material m]\n"
    "           airfoil <file.dat> [scale S] [out DIR]                top + bottom curves for SolidWorks\n"
    "VIEW       map [truth] (live, in the console) · watch (live fleet table, Esc stops) · fx on|off\n"
    "           gui (plain GUI) · console · layer none|sim|satellite · truth on|off · sweep on|off\n"
    "SESSION    login · logout · clear · help · type / for the command list\n"
    "AGENT      agent on|off · agent url <http://host:port> · agent model <name> · agent models\n"
    "           agent start · agent stop (frees memory) · agent status · agent idle <min> · agent server <command>|auto\n"
    "           agent auto on|off (run acting commands without asking; never for lost) · agent reset\n"
    "           in agent mode plain text goes to the model; /command runs a command yourself\n"
    "KEYS       F2 console / GUI · F12 console in the GUI · Ctrl+L focus · PgUp/PgDn scroll · Tab · ↑ history";

QString verbOf(const QString &line) {
    QString v = line.trimmed().section(QLatin1Char(' '), 0, 0).toLower();
    return v == QStringLiteral("sim") ? QStringLiteral("sim ") + line.trimmed().section(QLatin1Char(' '), 1, 1).toLower() : v;
}
bool acting(const QString &line) {
    for (const QString &part : line.split(QLatin1Char(';'), Qt::SkipEmptyParts)) {
        const QString v = verbOf(part);
        if (kActing.contains(v) || v == QStringLiteral("sim start") || v == QStringLiteral("sim stop")) return true;
    }
    return false;
}
}  // namespace

void MainWindow::setupTerminal() {
    agent_ = new Agent(this);
    QSettings st;
    agent_->setEndpoint(QUrl(st.value(QStringLiteral("agent/url"), agent_->endpoint().toString()).toString()));
    agent_->setModel(st.value(QStringLiteral("agent/model"), agent_->model()).toString());
    autoApprove_ = st.value(QStringLiteral("agent/auto"), false).toBool();
    server_ = new ModelServer(this);
    server_->setEndpoint(agent_->endpoint());
    server_->setModel(agent_->model());
    server_->setCommand(st.value(QStringLiteral("agent/server")).toString());
    server_->setIdleMinutes(st.value(QStringLiteral("agent/idle"), 15).toInt());
    connect(server_, &ModelServer::stateChanged, this, &MainWindow::refreshAgentLabel);
    connect(server_, &ModelServer::message, this, [this](const QString &m, bool warn) { terminal_->print(m, warn ? theme::kWarn : theme::kDim); });
    connect(terminal_, &Terminal::stopModelRequested, server_, &ModelServer::stop);
    connect(server_, &ModelServer::needsPull, this, [this](const QString &model) {
        terminal_->askConfirm(tr("%1 is not downloaded. Download it now with Ollama (several GB, once)?").arg(model), [this, model](bool yes) {
            if (!yes) {
                terminal_->print(tr("not downloaded. Pick a model you have: agent model <name> (agent models lists them)"), theme::kDim);
                pendingAsk_.clear();
                return;
            }
            QPointer<RunBlock> block = new RunBlock(tr("ollama pull %1").arg(model));
            terminal_->addBlock(block);
            auto conn = std::make_shared<QMetaObject::Connection>();
            *conn = connect(server_, &ModelServer::pullLine, this, [block](const QString &l) { if (block) block->addLine(l); });
            server_->pull([this, block, conn](bool ok) {
                disconnect(*conn);
                if (block) block->finish(ok, ok ? tr("model ready") : tr("download failed"));
                if (ok && !pendingAsk_.isEmpty()) askAgent(std::exchange(pendingAsk_, QString()));
            });
        }, tr("DOWNLOAD MODEL"));
    });
    refreshAgentLabel();
    terminal_->setCompletions({QStringLiteral("area"), QStringLiteral("status"), QStringLiteral("tasks"), QStringLiteral("select"),
                               QStringLiteral("goto"), QStringLiteral("orbit"), QStringLiteral("hold"), QStringLiteral("rtb"),
                               QStringLiteral("resume"), QStringLiteral("lost"), QStringLiteral("flight"), QStringLiteral("approve"),
                               QStringLiteral("reject"), QStringLiteral("pause"), QStringLiteral("unpause"), QStringLiteral("sim"),
                               QStringLiteral("list"), QStringLiteral("start"), QStringLiteral("stop"), QStringLiteral("test"),
                               QStringLiteral("pytest"), QStringLiteral("scenarios"), QStringLiteral("fleet"), QStringLiteral("lint"),
                               QStringLiteral("models"), QStringLiteral("units"), QStringLiteral("log"), QStringLiteral("analyse"),
                               QStringLiteral("balance"), QStringLiteral("synth"), QStringLiteral("cad"), QStringLiteral("airfoil"),
                               QStringLiteral("build"), QStringLiteral("flighttest"), QStringLiteral("fly"), QStringLiteral("replay"), QStringLiteral("electronics"),
                               QStringLiteral("gear"), QStringLiteral("tricycle"), QStringLiteral("taildragger"),
                               QStringLiteral("configure"), QStringLiteral("tune"), QStringLiteral("mission"), QStringLiteral("loads"), QStringLiteral("hold"), QStringLiteral("endurance"), QStringLiteral("range"), QStringLiteral("glide"), QStringLiteral("vtail"), QStringLiteral("canard"), QStringLiteral("winglets"),
                               QStringLiteral("maneuver"), QStringLiteral("turbulence"), QStringLiteral("elevator-doublet"), QStringLiteral("aileron-doublet"),
                               QStringLiteral("rudder-doublet"), QStringLiteral("phugoid"), QStringLiteral("stall"), QStringLiteral("spin"), QStringLiteral("developed-spin"), QStringLiteral("landing"), QStringLiteral("takeoff"),
                               QStringLiteral("layer"), QStringLiteral("satellite"), QStringLiteral("truth"), QStringLiteral("sweep"),
                               QStringLiteral("login"), QStringLiteral("logout"), QStringLiteral("clear"), QStringLiteral("help"),
                               QStringLiteral("agent"), QStringLiteral("models"), QStringLiteral("auto"), QStringLiteral("swarm_winged"),
                               QStringLiteral("swarm_contested"), QStringLiteral("home"), QStringLiteral("ops"), QStringLiteral("design"),
                               QStringLiteral("code"), QStringLiteral("field"), QStringLiteral("map"), QStringLiteral("watch"), QStringLiteral("unwatch"), QStringLiteral("fx"), QStringLiteral("gui"), QStringLiteral("console"), QStringLiteral("history"), QStringLiteral("FWX"), QStringLiteral("FLX"), QStringLiteral("QPX"), QStringLiteral("FWX-01")});
    using C = Terminal::Command;
    terminal_->setCommands({
        C{QStringLiteral("help"), {}, tr("every command, grouped")},
        C{QStringLiteral("status"), {}, tr("the fleet: state, battery, mode, position, link")},
        C{QStringLiteral("watch"), {}, tr("the fleet table, live (Esc stops)")},
        C{QStringLiteral("map"), QStringLiteral("[truth]"), tr("a live map in the console")},
        C{QStringLiteral("tasks"), {}, tr("task requests waiting for you")},
        C{QStringLiteral("select"), QStringLiteral("<ids|all|none>"), tr("select drones")},
        C{QStringLiteral("goto"), QStringLiteral("<ids> <east> <north> [alt A]"), tr("fly there and stay (wings loiter)")},
        C{QStringLiteral("orbit"), QStringLiteral("<ids> <east> <north> [r R] [for S] [alt A]"), tr("circle a point, then resume")},
        C{QStringLiteral("hold"), QStringLiteral("<ids>"), tr("stay where it is")},
        C{QStringLiteral("rtb"), QStringLiteral("<ids>"), tr("return to base")},
        C{QStringLiteral("resume"), QStringLiteral("<ids>"), tr("back to the survey")},
        C{QStringLiteral("flight"), QStringLiteral("<ids> [speed V] [alt A]"), tr("cruise speed and altitude from now on")},
        C{QStringLiteral("lost"), QStringLiteral("<id>"), tr("declare a drone lost (revokes its keys)")},
        C{QStringLiteral("approve"), QStringLiteral("<task>"), tr("approve a task request")},
        C{QStringLiteral("reject"), QStringLiteral("<task>"), tr("reject a task request")},
        C{QStringLiteral("pause"), {}, tr("pause the mission")},
        C{QStringLiteral("unpause"), {}, tr("carry on")},
        C{QStringLiteral("sim list"), {}, tr("scenarios you can fly")},
        C{QStringLiteral("sim start"), QStringLiteral("<name> [speed X]"), tr("fly a scenario live")},
        C{QStringLiteral("sim stop"), {}, tr("stop the simulator")},
        C{QStringLiteral("test"), QStringLiteral("pytest|scenarios|fleet|lint"), tr("run a test suite")},
        C{QStringLiteral("models"), {}, tr("your drone models, drawn")},
        C{QStringLiteral("units"), {}, tr("your physical drones")},
        C{QStringLiteral("analyse"), QStringLiteral("<CODE> [rev N]"), tr("vortex lattice, stability, endurance")},
        C{QStringLiteral("balance"), QStringLiteral("<CODE|file.toml> [rev N] [target PCT]"), tr("CG, static margin, exact battery shift & ballast")},
        C{QStringLiteral("cad"), QStringLiteral("<CODE>"), tr("open model in interactive 3D CAD studio")},
        C{QStringLiteral("airfoil"), QStringLiteral("<file.dat> [scale S] [out DIR]"), tr("split an airfoil into top/bottom SolidWorks curves")},
        C{QStringLiteral("flighttest"), QStringLiteral("<CODE|file.toml> [rev N] [alt M]"), tr("V-n gust envelope, climb/turn, CG-sweep 6-DoF check")},
        C{QStringLiteral("fly"), QStringLiteral("<CODE> [maneuver M] [turbulence X] [speed V] [rev N]"), tr("6-DOF flight: the test card, or one manoeuvre")},
        C{QStringLiteral("replay"), QString(), tr("Replay the last manoeuvre flown on the 3D model")},
        C{QStringLiteral("gear"), QStringLiteral("<CODE> [tricycle|taildragger|none] [rev N]"), tr("check the landing gear, or lay one out in 3D (unsaved)")},
        C{QStringLiteral("configure"), QStringLiteral("<CODE> [add KIND] [remove N] [margin PCT] [vh X] [vv Y]"), tr("tail volumes; add/remove a surface or size the tails in 3D (unsaved)")},
        C{QStringLiteral("loads"), QStringLiteral("<CODE> [g N] [rev N]"), tr("wing loads (manoeuvre and gust) and the spar's margin of safety")},
        C{QStringLiteral("mission"), QStringLiteral("<CODE> [hold|clear] [rev N]"), tr("the requirements it is for, met or missed; hold or clear them in 3D (unsaved)")},
        C{QStringLiteral("tune"), QStringLiteral("<CODE> [endurance|range|glide|stall] [rev N]"), tr("optimise wing, stab and battery station for one figure, in 3D (unsaved)")},
        C{QStringLiteral("electronics"), QStringLiteral("<CODE|file.toml> [autopilot ...] [redundancy ...] [export]"), tr("power tree, FC pinout, 3D harness, SVG/BOM/KiCad")},
        C{QStringLiteral("build"), QStringLiteral("config <cfg> code <CODE> span <m>"), tr("compose & VLM-balance a complex multi-surface aircraft")},
        C{QStringLiteral("synth"), QStringLiteral("family <fam> payload <kg> endurance <min> [write CODE] | like <CODE>"), tr("mathematically optimise & certify a new aircraft, or redesign one for its mission")},
        C{QStringLiteral("history"), QStringLiteral("<CODE>"), tr("design revisions and what changed")},
        C{QStringLiteral("log"), QStringLiteral("<TAIL>"), tr("a drone's logbook")},
        C{QStringLiteral("layer"), QStringLiteral("none|sim|satellite"), tr("map imagery")},
        C{QStringLiteral("truth"), QStringLiteral("on|off"), tr("simulation truth on the maps")},
        C{QStringLiteral("sweep"), QStringLiteral("on|off"), tr("radar sweep animation")},
        C{QStringLiteral("area"), QStringLiteral("home|design|electronics|code|test|ops|sim|field"), tr("open a GUI area (sim, field: Operations → Launch)")},
        C{QStringLiteral("gui"), {}, tr("the plain GUI (F2)")},
        C{QStringLiteral("console"), {}, tr("back to the full-screen console")},
        C{QStringLiteral("fx"), QStringLiteral("on|off"), tr("scanlines, glow, typewriter")},
        C{QStringLiteral("agent on"), {}, tr("plain text goes to the local model (starts it)")},
        C{QStringLiteral("agent off"), {}, tr("typed commands only")},
        C{QStringLiteral("agent start"), {}, tr("start the local model server now")},
        C{QStringLiteral("agent stop"), {}, tr("shut the model down, free its memory")},
        C{QStringLiteral("agent status"), {}, tr("model, server, idle stop, auto-approve")},
        C{QStringLiteral("agent model"), QStringLiteral("<name>"), tr("which model to use")},
        C{QStringLiteral("agent models"), {}, tr("models the server has")},
        C{QStringLiteral("agent url"), QStringLiteral("<http://host:port>"), tr("where the model server listens")},
        C{QStringLiteral("agent server"), QStringLiteral("<command>|auto"), tr("how to start the server (default: ollama serve)")},
        C{QStringLiteral("agent idle"), QStringLiteral("<minutes>"), tr("stop the server after this long unused (0: never)")},
        C{QStringLiteral("agent auto"), QStringLiteral("on|off"), tr("act without asking (never for lost)")},
        C{QStringLiteral("agent reset"), {}, tr("forget the conversation")},
        C{QStringLiteral("login"), {}, tr("log in to the live ground station")},
        C{QStringLiteral("logout"), {}, tr("log out")},
        C{QStringLiteral("clear"), {}, tr("clear the console")},
    });
    connect(terminal_, &Terminal::submitted, this, &MainWindow::onTerminalLine);
    connect(terminal_, &Terminal::agentModeChanged, this, [this](bool on) {
        QSettings().setValue(QStringLiteral("agent/on"), on);
        if (on) {
            terminal_->print(tr("agent mode: plain text goes to %1 at %2; /command runs a command yourself").arg(agent_->model(), agent_->endpoint().toString()), theme::kDim);
            startModel(false);  // warm it up now: the first answer comes sooner
        }
    });
    connect(agent_, &Agent::busyChanged, this, [this](bool b) { terminal_->setBusy(b ? tr("thinking") : QString()); });
    // while an action waits for the operator, say so instead of "thinking"
    connect(agent_, &Agent::replied, this, [this](const QString &text) {
        if (!text.trimmed().isEmpty()) terminal_->print(QStringLiteral("agent › ") + text.trimmed(), theme::kAcid);
    });
    connect(agent_, &Agent::failed, this, [this](const QString &err) {
        terminal_->print(tr("agent: %1").arg(err), theme::kSignal);
        if (err.contains(QStringLiteral("no model")))
            terminal_->print(tr("  start a local model server, e.g. Ollama:  curl -fsSL https://ollama.com/install.sh | sh  then  ollama pull qwen2.5:7b-instruct\n"
                                "  or point the agent elsewhere:  agent url http://127.0.0.1:1234  ·  agent model <name>"), theme::kDim);
    });
    connect(agent_, &Agent::toolRequested, this, [this](const Agent::ToolCall &c) {
        server_->touch();
        onToolCall(c.id, c.name, c.args);
    });
    auto *fold = new QAction(this);  // GUI mode: drop the console in along the bottom, or take it away
    fold->setShortcut(QKeySequence(Qt::Key_F12));
    connect(fold, &QAction::triggered, this, [this]() {
        if (uiTerminal_) return;
        terminal_->setVisible(!terminal_->isVisible());
        if (terminal_->isVisible()) terminal_->focusInput();
    });
    addAction(fold);
    auto *mode = new QAction(this);
    mode->setShortcut(QKeySequence(Qt::Key_F2));
    connect(mode, &QAction::triggered, this, [this]() { setUiMode(!uiTerminal_); });
    addAction(mode);
    connect(terminal_, &Terminal::guiRequested, this, [this]() { setUiMode(false); });
    connect(terminal_, &Terminal::escapePressed, this, [this]() {
        if (liveTable_) terminal_->print(tr("watch stopped"), theme::kDim);
        liveTable_ = nullptr;
    });
    auto *focus = new QAction(this);
    focus->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_L));
    connect(focus, &QAction::triggered, this, [this]() {
        terminal_->setVisible(true);
        terminal_->setCollapsed(false);
        terminal_->focusInput();
    });
    addAction(focus);
    terminal_->setAgentMode(st.value(QStringLiteral("agent/on"), false).toBool());
}

void MainWindow::setUiMode(bool terminal) {
    uiTerminal_ = terminal;
    QSettings().setValue(QStringLiteral("ui/terminal"), terminal);
    areas_->setVisible(!terminal);
    strip_->setVisible(!terminal);
    rail_->setVisible(!terminal);
    terminal_->setFullScreen(terminal);
    if (termButtons_) termButtons_->setVisible(terminal);
    terminal_->setVisible(terminal);  // GUI mode: F12 drops the console in
    if (terminal) terminal_->focusInput();
}

void MainWindow::bootConsole() {
    QList<QPair<QString, QColor>> lines;
    const QString py = paths::python();
    lines.append({tr("repository   %1").arg(paths::repoRoot()), theme::kDim});
    lines.append({tr("python       %1").arg(py), theme::kDim});
    lines.append({tr("agent        %1 @ %2 · server: %3 · starts when needed (agent on)")
                       .arg(agent_->model(), agent_->endpoint().toString(), server_->resolvedCommand().isEmpty() ? tr("none installed") : server_->resolvedCommand()), theme::kDim});
    lines.append({tr("ready. type / for every command · map · status · sim start winged · analyse FWX · F2 plain GUI"), theme::kAcid});
    terminal_->boot(lines);
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("list")}, [this](const QJsonDocument &doc, const QString &) {
        if (doc.isNull()) return;
        const QJsonObject o = doc.object();
        QTimer::singleShot(terminal_->effects() ? 700 : 0, this, [this, o]() {
            terminal_->print(tr("fleet        %1 models · %2 units · %3 errors · %4 warnings")
                                 .arg(o.value(QStringLiteral("models")).toArray().size()).arg(o.value(QStringLiteral("units")).toArray().size())
                                 .arg(o.value(QStringLiteral("errors")).toInt()).arg(o.value(QStringLiteral("warnings")).toInt()),
                             o.value(QStringLiteral("errors")).toInt() ? theme::kSignal : theme::kDim);
        });
    });
}

void MainWindow::refreshAgentLabel() {
    terminal_->setAgentLabel(QStringLiteral("%1 @ %2%3").arg(agent_->model(), agent_->endpoint().authority(), autoApprove_ ? tr(" · AUTO") : QString()));
    if (!server_) return;
    const auto st = server_->state();
    const QColor c = st == ModelServer::State::Up || st == ModelServer::State::External ? theme::kAcid
                   : st == ModelServer::State::Failed ? theme::kSignal : st == ModelServer::State::Off ? theme::kDim : theme::kWarn;
    terminal_->setModelState(server_->stateText(), c, server_->ours() || st == ModelServer::State::External);
    if (assistant_)
        assistant_->setAgent(QStringLiteral("%1 · %2").arg(agent_->model(), server_->stateText()),
                             st == ModelServer::State::Up || st == ModelServer::State::External);
}

void MainWindow::startModel(bool quiet) {
    server_->ensure([this, quiet](bool ok, const QString &msg) {
        if (!msg.isEmpty() && (!quiet || !ok)) terminal_->print(msg, ok ? theme::kDim : theme::kWarn);
        if (ok && !pendingAsk_.isEmpty()) askAgent(std::exchange(pendingAsk_, QString()));
    });
}

void MainWindow::askAgent(const QString &text) {
    if (server_->state() != ModelServer::State::Up && server_->state() != ModelServer::State::External) {
        pendingAsk_ = text;  // asked before the model is up: start it, then ask
        terminal_->setBusy(tr("starting the model"));
        startModel(false);
        return;
    }
    server_->touch();
    agent_->ask(text);
}

void MainWindow::onTerminalLine(const QString &line) {
    if (terminal_->agentMode() && !line.startsWith(QLatin1Char('/'))) {
        terminal_->echo(line, true);
        if (agent_->busy()) {
            terminal_->print(tr("the agent is still working; wait, or type /agent reset"), theme::kWarn);
            return;
        }
        askAgent(line);
        return;
    }
    const QString cmd = line.startsWith(QLatin1Char('/')) ? line.mid(1) : line;
    terminal_->echo(cmd, false);
    blockShown_ = false;
    runCommand(cmd, false, [this](const QString &out) {
        if (out.isEmpty() || (blockShown_ && !out.startsWith(QStringLiteral("error")))) return;
        terminal_->print(out, out.startsWith(QStringLiteral("error")) ? theme::kSignal : theme::kBone);
    });
}

void MainWindow::onToolCall(const QString &id, const QString &name, const QJsonObject &args) {
    const QString cmd = Agent::toCommand(name, args);
    if (cmd.isEmpty()) {
        agent_->toolResult(id, QStringLiteral("error: malformed call to %1").arg(name));
        return;
    }
    if (verbOf(cmd) == QStringLiteral("agent")) {  // the model may not reconfigure itself
        agent_->toolResult(id, QStringLiteral("error: agent settings are for the operator only"));
        return;
    }
    terminal_->print(QStringLiteral("  ▸ %1").arg(cmd), theme::kDim);
    auto run = [this, id, cmd]() {
        blockShown_ = false;
        runCommand(cmd, true, [this, id](const QString &out) {
            if (!out.isEmpty() && !blockShown_) terminal_->print(out, out.startsWith(QStringLiteral("error")) ? theme::kSignal : theme::kDim);
            agent_->toolResult(id, out);
        });
    };
    bool lost = false;  // declaring a drone lost always asks, even with auto-approve
    for (const QString &part : cmd.split(QLatin1Char(';'), Qt::SkipEmptyParts)) lost = lost || verbOf(part) == QStringLiteral("lost");
    if (!acting(cmd) || (autoApprove_ && !lost)) {
        run();
        return;
    }
    confirms_.append({cmd, [this, id, run](bool yes) {
                          if (yes) run();
                          else agent_->toolResult(id, QStringLiteral("the operator declined this command"));
                      }});
    if (confirms_.size() == 1) nextConfirm();
}

void MainWindow::nextConfirm() {
    if (confirms_.isEmpty()) return;
    const Confirm c = confirms_.first();
    terminal_->setBusy(tr("waiting for your y/N"));
    terminal_->askConfirm(c.command, [this, c](bool yes) {
        confirms_.removeFirst();
        terminal_->setBusy(agent_->busy() ? tr("thinking") : QString());
        c.answer(yes);
        nextConfirm();
    });
}

void MainWindow::runCommand(const QString &line, bool fromAgent, std::function<void(QString)> done) {
    // several commands: run one after the other, outputs joined
    const QStringList parts = line.split(QLatin1Char(';'), Qt::SkipEmptyParts);
    if (parts.size() > 1) {
        auto outs = std::make_shared<QStringList>();
        auto step = std::make_shared<std::function<void(int)>>();
        *step = [this, parts, fromAgent, done, outs, step](int i) {
            if (i >= parts.size()) {
                done(outs->join(QLatin1Char('\n')));
                return;
            }
            runCommand(parts[i], fromAgent, [outs, step, i](const QString &o) {
                if (!o.isEmpty()) *outs << o;
                (*step)(i + 1);
            });
        };
        (*step)(0);
        return;
    }
    const QStringList t = line.trimmed().split(QLatin1Char(' '), Qt::SkipEmptyParts);
    if (t.isEmpty()) return done(QString());
    const QString verb = t[0].toLower();
    auto arg = [&](int i) { return t.value(i); };
    auto kw = [&](const QString &key, double fallback) {  // "alt 80", "speed 12", "r 200", "for 60"
        for (int i = 1; i + 1 < t.size(); ++i)
            if (t[i].compare(key, Qt::CaseInsensitive) == 0) return t[i + 1].toDouble();
        return fallback;
    };
    auto hasKw = [&](const QString &key) {
        for (int i = 1; i + 1 < t.size(); ++i)
            if (t[i].compare(key, Qt::CaseInsensitive) == 0) return true;
        return false;
    };
    auto kwStr = [&](const QString &key, const QString &fallback = QString()) {
        for (int i = 1; i + 1 < t.size(); ++i)
            if (t[i].compare(key, Qt::CaseInsensitive) == 0) return t[i + 1];
        return fallback;
    };
    auto alive = [this]() {
        QList<int> ids;
        for (const QJsonValue &v : lastFrame_.value(QStringLiteral("d")).toArray())
            if (v.toObject().value(QStringLiteral("alive")).toInt()) ids << v.toObject().value(QStringLiteral("id")).toInt();
        return ids;
    };
    auto parseIds = [&](const QString &s, QString *err) {
        QList<int> ids;
        if (s.compare(QStringLiteral("all"), Qt::CaseInsensitive) == 0) return alive();
        if (s.compare(QStringLiteral("sel"), Qt::CaseInsensitive) == 0) {
            ids = QList<int>(sel_.begin(), sel_.end());
            std::sort(ids.begin(), ids.end());
            if (ids.isEmpty()) *err = QStringLiteral("error: nothing selected");
            return ids;
        }
        const QList<int> known = alive();
        for (QString p : s.split(QLatin1Char(','), Qt::SkipEmptyParts)) {
            if (p.startsWith(QLatin1Char('D'), Qt::CaseInsensitive)) p = p.mid(1);
            bool ok = false;
            const int id = p.toInt(&ok);
            if (!ok) {
                *err = QStringLiteral("error: %1 is not a drone id").arg(p);
                return QList<int>();
            }
            if (!known.isEmpty() && !known.contains(id)) {
                *err = QStringLiteral("error: no live drone D%1").arg(id);
                return QList<int>();
            }
            ids << id;
        }
        if (ids.isEmpty()) *err = QStringLiteral("error: which drones? e.g. D11,D12 or sel or all");
        return ids;
    };
    auto needLogin = [this, &done]() {
        if (api_.loggedIn()) return false;
        done(QStringLiteral("error: no live session: start one with sim start <name>, or login"));
        return true;
    };

    if (verb == QStringLiteral("help") || verb == QStringLiteral("?")) {
        QString html = QStringLiteral("<table cellspacing='0' cellpadding='1'>");
        for (const QString &l : QString::fromUtf8(kHelp).split(QLatin1Char('\n'))) {
            const QString sec = l.left(11).trimmed(), rest = l.mid(11);
            html += QStringLiteral("<tr><td style='color:%1;padding-right:14px'>%2</td><td style='color:%3;white-space:pre'>%4</td></tr>")
                        .arg(theme::kAcid.name(), sec, theme::kBone.name(), rest.toHtmlEscaped());
        }
        terminal_->printHtml(html + QStringLiteral("</table>"));
        blockShown_ = true;
        return done(QString::fromUtf8(kHelp));
    }
    if (verb == QStringLiteral("gui")) {
        setUiMode(false);
        return done(QStringLiteral("plain GUI (F2 or ▣ CONSOLE returns)"));
    }
    if (verb == QStringLiteral("console") || verb == QStringLiteral("terminal")) {
        setUiMode(true);
        return done(QStringLiteral("console"));
    }
    if (verb == QStringLiteral("fx")) {
        terminal_->setEffects(arg(1).toLower() != QStringLiteral("off"));
        return done(terminal_->effects() ? QStringLiteral("effects on: scanlines, glow, typewriter") : QStringLiteral("effects off"));
    }
    if (verb == QStringLiteral("map")) {
        if (lastMeta_.isEmpty()) return done(QStringLiteral("error: no live picture yet: sim start <name>, then log in"));
        if (liveMap_) liveMap_->setSweep(false);  // the previous map block freezes where it is
        auto *m = new MapView;
        m->setMinimumHeight(uiTerminal_ ? 420 : 260);
        m->setCursor(theme::mapCrosshair());
        m->setStatic(lastMeta_, lastStatic_);
        m->setFrame(lastFrame_);
        m->setSelection(sel_);
        m->setImagery(map_->imagery());
        m->shareTerrain(*map_);
        if (arg(1).toLower() == QStringLiteral("truth")) m->setTruth(true);
        connect(m, &MapView::selectionChanged, this, [this](const QSet<int> &ids) { setSelection(ids, true); });
        connect(m, &MapView::pointPicked, this, [this](QPointF w) {
            picked_ = w;
            havePicked_ = true;
            terminal_->print(tr("point E %1 N %2   (goto sel %1 %2 · orbit sel %1 %2)").arg(qRound(w.x())).arg(qRound(w.y())), theme::kDim);
        });
        liveMap_ = m;
        terminal_->addBlock(m, tr("live map · %1 · click selects · right-click picks a point · wheel zooms").arg(scenarioName_));
        blockShown_ = true;
        return done(QStringLiteral("live map shown"));
    }
    if (verb == QStringLiteral("watch")) {
        if (!api_.loggedIn()) return done(QStringLiteral("error: no live session"));
        auto *t = new FleetTable;
        liveTable_ = t;
        terminal_->addBlock(t);
        blockShown_ = true;
        return done(QStringLiteral("watching the fleet (Esc or unwatch stops)"));
    }
    if (verb == QStringLiteral("unwatch")) {
        liveTable_ = nullptr;
        return done(QStringLiteral("watch stopped"));
    }
    if (verb == QStringLiteral("clear")) {
        terminal_->clear();
        return done(QString());
    }
    if (verb == QStringLiteral("area") || verb == QStringLiteral("go")) {
        QString a = arg(1).toLower();
        if (a == QStringLiteral("operations")) a = QStringLiteral("ops");
        if (a == QStringLiteral("simulator") || a == QStringLiteral("simulate")) a = QStringLiteral("sim");
        if (a == QStringLiteral("testing") || a == QStringLiteral("tests")) a = QStringLiteral("test");
        if (a == QStringLiteral("real")) a = QStringLiteral("field");
        if (uiTerminal_ && !fromAgent) setUiMode(false);  // the areas live in the GUI
        if (a == QStringLiteral("home")) showTab(kTabHome);
        else if (a == QStringLiteral("design")) showTab(kTabDesign);
        else if (a == QStringLiteral("electronics")) showDesignTab(DesignArea::kElectronics);
        else if (a == QStringLiteral("code")) showTab(kTabCode);
        else if (a == QStringLiteral("test")) {
            showTab(kTabCode);
            codeArea_->showTests();
        } else if (a == QStringLiteral("sim") || a == QStringLiteral("field")) {
            launch_->setReal(a == QStringLiteral("field"));
            showOps(kOpsLaunch);
        } else if (a == QStringLiteral("ops")) showOps(backend_.running() ? kOpsMap : kOpsLaunch);
        else return done(QStringLiteral("error: areas are home, design, electronics, code, sim, test, ops, field"));
        return done(QStringLiteral("area %1").arg(a));
    }
    if (verb == QStringLiteral("status")) {
        if (!api_.loggedIn()) return done(backend_.running() ? QStringLiteral("backend running, not logged in: login") : QStringLiteral("no live session: sim list, then sim start <name>"));
        QStringList out;
        int waiting = 0;
        for (const QJsonValue &tv : lastTasks_) waiting += tv.toObject().value(QStringLiteral("status")).toString() == QStringLiteral("pending");
        out << QStringLiteral("%1  %2  t=%3 s  %4%5").arg(lastState_.value(QStringLiteral("done")).toBool() ? QStringLiteral("ENDED") : QStringLiteral("LIVE"),
                                                          scenarioName_, QString::number(lastState_.value(QStringLiteral("t")).toDouble(), 'f', 0),
                                                          lastState_.value(QStringLiteral("paused")).toBool() ? QStringLiteral("PAUSED  ") : QString(),
                                                          waiting ? tr("%n task(s) waiting", nullptr, waiting) : tr("no tasks waiting"));
        static const char *kNav[] = {"NOMINAL", "DEGRADED", "LOST"};
        for (const QJsonValue &v : lastFrame_.value(QStringLiteral("d")).toArray()) {
            const QJsonObject d = v.toObject();
            const int id = d.value(QStringLiteral("id")).toInt();
            const bool up = d.value(QStringLiteral("alive")).toInt();
            const QJsonValue hops = d.value(QStringLiteral("hops"));
            out << QStringLiteral("D%1  %2 %3 %4 %5  E %6 N %7  %8%9")
                       .arg(id, -3).arg(droneModel_.value(id, QStringLiteral("—")), -7)
                       .arg(up ? QString::fromLatin1(kNav[std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2)]) : QStringLiteral("DOWN"), -8)
                       .arg(QStringLiteral("%1%").arg(qRound(d.value(QStringLiteral("bat")).toDouble() * 100)), 4)
                       .arg(d.value(QStringLiteral("mode")).toString().toUpper(), -11)
                       .arg(qRound(d.value(QStringLiteral("ex")).toDouble()), 5).arg(qRound(d.value(QStringLiteral("ey")).toDouble()), 5)
                       .arg(hops.isNull() ? QStringLiteral("no link") : QStringLiteral("%1 hop").arg(hops.toInt()))
                       .arg(d.value(QStringLiteral("air")).toString().isEmpty() ? QString() : QStringLiteral("  ") + d.value(QStringLiteral("air")).toString());
        }
        if (!fromAgent || terminal_->fullScreen()) {
            auto *t = new FleetTable;
            QList<FleetTable::Row> rows;
            for (const QJsonValue &v : lastFrame_.value(QStringLiteral("d")).toArray()) {
                const QJsonObject d = v.toObject();
                const int lvl = std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2);
                const bool up = d.value(QStringLiteral("alive")).toInt();
                rows.append({d.value(QStringLiteral("id")).toInt(), droneModel_.value(d.value(QStringLiteral("id")).toInt(), QStringLiteral("—")),
                             up ? QString::fromLatin1(kNav[lvl]) : QStringLiteral("DOWN"), d.value(QStringLiteral("mode")).toString().toUpper(),
                             d.value(QStringLiteral("air")).toString().toUpper(), d.value(QStringLiteral("bat")).toDouble(),
                             d.value(QStringLiteral("hops")).isNull() ? -1 : d.value(QStringLiteral("hops")).toInt(),
                             d.value(QStringLiteral("ex")).toDouble(), d.value(QStringLiteral("ey")).toDouble(), up, up ? lvl : 2});
            }
            t->setRows(rows, out.first());
            terminal_->addBlock(t);
            blockShown_ = true;
        }
        return done(out.join(QLatin1Char('\n')));
    }
    if (verb == QStringLiteral("tasks")) {
        QStringList out;
        for (const QJsonValue &tv : lastTasks_) {
            const QJsonObject tk = tv.toObject();
            if (tk.value(QStringLiteral("status")).toString() == QStringLiteral("pending"))
                out << QStringLiteral("#%1  %2  %3").arg(tk.value(QStringLiteral("id")).toInt()).arg(tk.value(QStringLiteral("capability")).toString(), tk.value(QStringLiteral("reason")).toString());
        }
        return done(out.isEmpty() ? QStringLiteral("no tasks waiting") : out.join(QLatin1Char('\n')));
    }
    if (verb == QStringLiteral("select")) {
        QString err;
        if (arg(1).compare(QStringLiteral("none"), Qt::CaseInsensitive) == 0) {
            setSelection({}, true);
            return done(QStringLiteral("selection cleared"));
        }
        const QList<int> ids = parseIds(arg(1), &err);
        if (!err.isEmpty()) return done(err);
        setSelection(QSet<int>(ids.begin(), ids.end()), true);
        showOps(kOpsMap);
        return done(QStringLiteral("selected %1").arg(arg(1)));
    }
    if (QStringList{QStringLiteral("goto"), QStringLiteral("orbit"), QStringLiteral("hold"), QStringLiteral("rtb"), QStringLiteral("resume"),
                    QStringLiteral("flight"), QStringLiteral("lost")}.contains(verb)) {
        if (needLogin()) return;
        QString err;
        const QList<int> ids = parseIds(arg(1), &err);
        if (!err.isEmpty()) return done(err);
        QJsonObject a;
        if (hasKw(QStringLiteral("alt"))) a.insert(QStringLiteral("alt_m"), kw(QStringLiteral("alt"), 0));
        if (verb == QStringLiteral("goto") || verb == QStringLiteral("orbit")) {
            bool okx = false, oky = false;
            const QPointF p(arg(2).toDouble(&okx), arg(3).toDouble(&oky));
            if (!okx || !oky) return done(QStringLiteral("error: %1 <ids> <east> <north>").arg(verb));
            if (verb == QStringLiteral("orbit")) {
                a.insert(QStringLiteral("radius_m"), kw(QStringLiteral("r"), 150));
                a.insert(QStringLiteral("duration_s"), kw(QStringLiteral("for"), 120));
            }
            map_->setPicked(p);
            return commandDrones(verb == QStringLiteral("orbit") ? QStringLiteral("investigate") : QStringLiteral("goto"), ids, &p, a, done);
        }
        if (verb == QStringLiteral("flight")) {
            if (hasKw(QStringLiteral("speed"))) a.insert(QStringLiteral("speed_mps"), kw(QStringLiteral("speed"), 0));
            if (a.isEmpty()) return done(QStringLiteral("error: flight <ids> speed V and/or alt A"));
            return commandDrones(QStringLiteral("set_flight"), ids, nullptr, a, done);
        }
        if (verb == QStringLiteral("lost")) {
            if (ids.size() != 1) return done(QStringLiteral("error: declare one drone lost at a time"));
            return commandDrones(QStringLiteral("declare_lost"), ids, nullptr, {}, done);
        }
        return commandDrones(verb, ids, nullptr, {}, done);
    }
    if (verb == QStringLiteral("approve") || verb == QStringLiteral("reject")) {
        if (needLogin()) return;
        bool ok = false;
        const int id = arg(1).remove(QLatin1Char('#')).toInt(&ok);
        if (!ok) return done(QStringLiteral("error: %1 <task number> (see tasks)").arg(verb));
        const bool yes = verb == QStringLiteral("approve");
        api_.decideTask(id, yes, [id, yes, done](int status, const QJsonObject &) {
            done(status == 200 ? QStringLiteral("task #%1 %2").arg(id).arg(yes ? QStringLiteral("approved") : QStringLiteral("rejected"))
                               : QStringLiteral("error: task #%1 refused (%2)").arg(id).arg(status));
        });
        return;
    }
    if (verb == QStringLiteral("pause") || verb == QStringLiteral("unpause")) {
        if (needLogin()) return;
        const bool on = verb == QStringLiteral("pause");
        api_.pause(on, [on, done](int status, const QJsonObject &) {
            done(status == 200 ? (on ? QStringLiteral("paused") : QStringLiteral("running")) : QStringLiteral("error: refused (%1)").arg(status));
        });
        return;
    }
    if (verb == QStringLiteral("sim")) {
        const QString sub = arg(1).toLower();
        const QDir dir(paths::repoRoot() + QStringLiteral("/scenarios"));
        if (sub == QStringLiteral("list") || sub.isEmpty()) {
            QStringList out;
            QString html = QStringLiteral("<table cellspacing='0' cellpadding='3'>");
            static const QRegularExpression descRe(QStringLiteral("^description\\s*=\\s*\"(.*)\"\\s*$"), QRegularExpression::MultilineOption);
            for (const QString &f : dir.entryList({QStringLiteral("swarm_*.toml")}, QDir::Files, QDir::Name)) {
                QFile file(dir.filePath(f));
                QString desc;
                if (file.open(QIODevice::ReadOnly)) desc = descRe.match(QString::fromUtf8(file.readAll())).captured(1);
                out << f.chopped(5);
                html += QStringLiteral("<tr><td style='color:%1;padding-right:16px;white-space:nowrap'>%2</td><td style='color:%3'>%4</td></tr>")
                            .arg(theme::kAcid.name(), f.chopped(5).mid(6), theme::kDim.name(), desc.left(170).toHtmlEscaped() + (desc.size() > 170 ? QStringLiteral("…") : QString()));
            }
            terminal_->printHtml(html + QStringLiteral("</table>"));
            blockShown_ = true;
            return done(out.join(QStringLiteral("   ")) + QStringLiteral("\nsim start <name> [speed X]"));
        }
        if (sub == QStringLiteral("stop")) {
            backend_.stop();
            return done(QStringLiteral("backend stopped"));
        }
        if (sub == QStringLiteral("start")) {
            const QString want = arg(2).toLower();
            QString file;
            for (const QString &f : dir.entryList({QStringLiteral("*.toml")}, QDir::Files, QDir::Name))
                if (!want.isEmpty() && (f.chopped(5) == want || f.chopped(5) == QStringLiteral("swarm_") + want)) file = f;
            if (file.isEmpty()) return done(QStringLiteral("error: no scenario %1 (sim list)").arg(want));
            startBackend(QStringLiteral("scenarios/") + file, kw(QStringLiteral("speed"), 5));
            showOps(kOpsMap);
            return done(QStringLiteral("starting %1: log in when the dialog opens").arg(file.chopped(5)));
        }
        return done(QStringLiteral("error: sim list | start <name> [speed X] | stop"));
    }
    if (verb == QStringLiteral("test")) {
        static const QHash<QString, QStringList> suites = {
            {QStringLiteral("pytest"), {QStringLiteral("-m"), QStringLiteral("pytest"), QStringLiteral("-q")}},
            {QStringLiteral("scenarios"), {QStringLiteral("-m"), QStringLiteral("swarmnet.sim"), QStringLiteral("scenarios"), QStringLiteral("--compare")}},
            {QStringLiteral("fleet"), {QStringLiteral("-m"), QStringLiteral("swarmnet.design"), QStringLiteral("check")}},
            {QStringLiteral("lint"), {QStringLiteral("-m"), QStringLiteral("ruff"), QStringLiteral("check"), QStringLiteral(".")}}};
        const QString which = arg(1).toLower();
        if (!suites.contains(which)) return done(QStringLiteral("error: test pytest|scenarios|fleet|lint"));
        if (termProc_) return done(QStringLiteral("error: a test is already running"));
        termProc_ = new QProcess(this);
        termProc_->setWorkingDirectory(paths::repoRoot());
        termProc_->setProcessChannelMode(QProcess::MergedChannels);
        auto tail = std::make_shared<QStringList>();
        QPointer<RunBlock> block = new RunBlock(tr("test %1").arg(which));
        terminal_->addBlock(block);
        blockShown_ = true;
        connect(termProc_, &QProcess::readyRead, this, [this, tail, block]() {
            for (const QString &l : QString::fromUtf8(termProc_->readAll()).split(QLatin1Char('\n'), Qt::SkipEmptyParts)) {
                if (block) block->addLine(l);
                *tail << l;
                if (tail->size() > 25) tail->removeFirst();
            }
        });
        connect(termProc_, &QProcess::finished, this, [this, which, tail, done, block](int code, QProcess::ExitStatus) {
            termProc_->deleteLater();
            termProc_ = nullptr;
            terminal_->setBusy(QString());
            if (block) block->finish(code == 0, tail->isEmpty() ? QString() : tail->last());
            done(QStringLiteral("%1 %2 (exit %3)\n").arg(which.toUpper(), code == 0 ? QStringLiteral("PASSED") : QStringLiteral("FAILED")).arg(code)
                 + tail->mid(std::max<qsizetype>(0, tail->size() - 8)).join(QLatin1Char('\n')));
        });
        terminal_->setBusy(tr("running %1").arg(which));
        termProc_->start(paths::python(), suites.value(which));
        return;
    }
    if (verb == QStringLiteral("models") || verb == QStringLiteral("units")) {
        const bool models = verb == QStringLiteral("models");
        QPointer<QWidget> slot = terminal_->reserve();
        py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("list")}, [this, models, done, slot](const QJsonDocument &doc, const QString &err) {
            if (doc.isNull()) return done(QStringLiteral("error: ") + err);
            const QJsonObject o = doc.object();
            QStringList text;
            if (models) {
                auto *row = new QWidget;
                auto *rl = new QHBoxLayout(row);
                rl->setContentsMargins(8, 8, 8, 8);
                rl->setSpacing(10);
                for (const QJsonValue &v : o.value(QStringLiteral("models")).toArray()) {
                    const QJsonObject m = v.toObject();
                    const QString code = m.value(QStringLiteral("codename")).toString();
                    text << QStringLiteral("%1  %2  %3  rev %4  %5 kg").arg(code, m.value(QStringLiteral("name")).toString(), m.value(QStringLiteral("type")).toString())
                                .arg(m.value(QStringLiteral("latest")).toInt()).arg(m.value(QStringLiteral("mass_kg")).toDouble(), 0, 'f', 2);
                    auto *card = new QWidget;
                    auto *cl = new QVBoxLayout(card);
                    cl->setContentsMargins(0, 0, 0, 0);
                    auto *plan = new PlanformView;
                    plan->setFixedSize(220, 150);
                    auto *lab = new QLabel(QStringLiteral("<span style='color:%1'>%2</span>  <span style='color:%3'>%4</span><br><span style='color:%5'>%6 · REV %7 · %8 KG</span>")
                                               .arg(theme::kAcid.name(), code, theme::kBone.name(), m.value(QStringLiteral("name")).toString().toUpper(), theme::kDim.name(),
                                                    m.value(QStringLiteral("type")).toString().toUpper().replace(QLatin1Char('_'), QLatin1Char('-')))
                                               .arg(m.value(QStringLiteral("latest")).toInt()).arg(m.value(QStringLiteral("mass_kg")).toDouble(), 0, 'f', 2));
                    lab->setFont(theme::ui(9.5));
                    cl->addWidget(plan);
                    cl->addWidget(lab);
                    rl->addWidget(card);
                    QPointer<PlanformView> pp = plan;
                    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("show"), code}, [pp](const QJsonDocument &d, const QString &) {
                        if (pp && !d.isNull()) pp->setModel(d.object().value(QStringLiteral("surfaces")).toArray(), d.object().value(QStringLiteral("cg_x")).toDouble());
                    });
                }
                rl->addStretch(1);
                terminal_->addBlock(row, tr("models · analyse <CODE> · history <CODE>"), slot);
            } else {
                QString html = QStringLiteral("<table cellspacing='0' cellpadding='3'>");
                for (const QJsonValue &v : o.value(QStringLiteral("units")).toArray()) {
                    const QJsonObject u = v.toObject();
                    text << QStringLiteral("%1  %2 rev %3  node %4  %5  %6 h").arg(u.value(QStringLiteral("tail")).toString(), u.value(QStringLiteral("model")).toString())
                                .arg(u.value(QStringLiteral("revision")).toInt()).arg(u.value(QStringLiteral("node_id")).toInt())
                                .arg(u.value(QStringLiteral("status")).toString()).arg(u.value(QStringLiteral("flight_hours")).toDouble(), 0, 'f', 1);
                    html += QStringLiteral("<tr><td style='color:%1;padding-right:16px'>%2</td><td style='color:%3;padding-right:16px'>%4 REV %5</td><td style='color:%6'>NODE %7 · %8 · %9 H</td></tr>")
                                .arg(theme::kAcid.name(), u.value(QStringLiteral("tail")).toString(), theme::kBone.name(), u.value(QStringLiteral("model")).toString())
                                .arg(u.value(QStringLiteral("revision")).toInt()).arg(theme::kDim.name()).arg(u.value(QStringLiteral("node_id")).toInt())
                                .arg(u.value(QStringLiteral("status")).toString().toUpper()).arg(u.value(QStringLiteral("flight_hours")).toDouble(), 0, 'f', 1);
                }
                auto *lab = new QLabel(html + QStringLiteral("</table>"));
                lab->setFont(theme::ui(10.5));
                terminal_->addBlock(lab, tr("units · log <TAIL>"), slot);
            }
            blockShown_ = true;
            done(text.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("log") || verb == QStringLiteral("history")) {
        const bool log = verb == QStringLiteral("log");
        if (arg(1).isEmpty()) return done(log ? QStringLiteral("error: log <TAIL>, e.g. log FWX-01") : QStringLiteral("error: history <CODE>, e.g. history FWX"));
        const QString key = log ? arg(1) : arg(1).toUpper();
        QPointer<QWidget> slot = terminal_->reserve();
        py::json(this, QStringLiteral("swarmnet.design"), {log ? QStringLiteral("unit") : QStringLiteral("history"), key}, [this, log, key, done, slot](const QJsonDocument &doc, const QString &err) {
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            QList<TimelineView::Entry> entries;
            QStringList text;
            if (log) {
                const QJsonArray l = doc.object().value(QStringLiteral("log")).toArray();
                for (qsizetype i = l.size() - 1; i >= 0; --i) {
                    const QJsonObject e = l[i].toObject();
                    const QString kind = e.value(QStringLiteral("kind")).toString();
                    const QColor c = kind == QStringLiteral("flight") ? theme::kAcid : kind == QStringLiteral("incident") ? theme::kSignal
                                   : (kind == QStringLiteral("repair") || kind == QStringLiteral("parts")) ? theme::kWarn : theme::kBone;
                    entries.append({e.value(QStringLiteral("date")).toString(), kind, e.value(QStringLiteral("hours")).toDouble() > 0 ? QStringLiteral("%1 H").arg(e.value(QStringLiteral("hours")).toDouble()) : QString(),
                                    {e.value(QStringLiteral("text")).toString()}, c});
                    text << QStringLiteral("%1 %2 %3").arg(e.value(QStringLiteral("date")).toString(), kind, e.value(QStringLiteral("text")).toString());
                }
            } else {
                const QJsonArray revs = doc.array();
                for (qsizetype i = revs.size() - 1; i >= 0; --i) {
                    const QJsonObject r = revs[i].toObject();
                    QStringList lines{r.value(QStringLiteral("notes")).toString()};
                    for (const QJsonValue &c : r.value(QStringLiteral("changes")).toArray()) lines << QStringLiteral("· ") + c.toString();
                    entries.append({r.value(QStringLiteral("date")).toString(), QStringLiteral("revision"), QStringLiteral("REV %1").arg(r.value(QStringLiteral("revision")).toInt()), lines,
                                    i == revs.size() - 1 ? theme::kAcid : theme::kBone});
                    text << QStringLiteral("rev %1: %2").arg(r.value(QStringLiteral("revision")).toInt()).arg(lines.join(QStringLiteral("; ")));
                }
            }
            auto *tl = new TimelineView;
            tl->setEntries(entries, tr("NOTHING YET"));
            tl->setMinimumHeight(std::min(460, tl->sizeHint().height()));
            terminal_->addBlock(tl, log ? tr("logbook · %1").arg(key) : tr("design history · %1").arg(key), slot);
            blockShown_ = true;
            done(text.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("analyse") || verb == QStringLiteral("analyze")) {
        const QString code = arg(1).toUpper();
        if (code.isEmpty()) return done(QStringLiteral("error: analyse <CODE> [rev N]"));
        const int rev = int(kw(QStringLiteral("rev"), 0));
        QStringList showArgs{QStringLiteral("show"), code}, args{QStringLiteral("analyse"), code};
        if (rev > 0) showArgs << QStringLiteral("--rev") << QString::number(rev), args << QStringLiteral("--rev") << QString::number(rev);
        if (!uiTerminal_) {
            showTab(kTabDesign);
            design_->analyseModel(code, rev);  // the GUI's charts too
        }
        terminal_->setBusy(tr("solving the vortex lattice"));
        QPointer<QWidget> slot = terminal_->reserve();
        py::json(this, QStringLiteral("swarmnet.design"), showArgs, [this, args, code, done, slot](const QJsonDocument &shown, const QString &err) {
            if (shown.isNull()) {
                terminal_->setBusy(QString());
                return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            }
            py::json(this, QStringLiteral("swarmnet.design"), args, [this, shown, code, done, slot](const QJsonDocument &doc, const QString &err2) {
                terminal_->setBusy(QString());
                if (doc.isNull()) return done(QStringLiteral("error: ") + err2.section(QLatin1Char('\n'), -1));
                const QJsonObject r = doc.object();
                const QJsonObject g = r.value(QStringLiteral("geometry")).toObject(), st = r.value(QStringLiteral("stability")).toObject();
                const QJsonObject trim = r.value(QStringLiteral("trim")).toObject(), p = r.value(QStringLiteral("performance")).toObject();
                QStringList text{QStringLiteral("%1 rev %2: %3 kg, span %4 m, AR %5").arg(code).arg(r.value(QStringLiteral("model")).toObject().value(QStringLiteral("revision")).toInt())
                                     .arg(g.value(QStringLiteral("mass_kg")).toDouble(), 0, 'f', 2).arg(g.value(QStringLiteral("b_ref")).toDouble(), 0, 'f', 2).arg(g.value(QStringLiteral("aspect_ratio")).toDouble(), 0, 'f', 1),
                                 QStringLiteral("stall %1 m/s · trim %2 · best glide L/D %3 at %4 m/s").arg(p.value(QStringLiteral("v_stall")).toDouble(), 0, 'f', 1)
                                     .arg(trim.value(QStringLiteral("v")).isNull() ? QStringLiteral("none") : QStringLiteral("%1 m/s").arg(trim.value(QStringLiteral("v")).toDouble(), 0, 'f', 1))
                                     .arg(p.value(QStringLiteral("ld_max")).toDouble(), 0, 'f', 1).arg(p.value(QStringLiteral("v_best_glide")).toDouble(), 0, 'f', 1),
                                 QStringLiteral("endurance %1 min · range %2 km · loiter %3 W · static margin %4%").arg(p.value(QStringLiteral("endurance_min")).toDouble(), 0, 'f', 0)
                                     .arg(p.value(QStringLiteral("range_km")).toDouble(), 0, 'f', 1).arg(p.value(QStringLiteral("p_cruise_w")).toDouble(), 0, 'f', 0)
                                     .arg(st.value(QStringLiteral("static_margin")).toDouble() * 100, 0, 'f', 1)};
                for (const QJsonValue &w : r.value(QStringLiteral("warnings")).toArray()) text << QStringLiteral("! ") + w.toString();
                auto *box = new QWidget;
                auto *bl = new QHBoxLayout(box);
                bl->setContentsMargins(6, 6, 6, 6);
                bl->setSpacing(8);
                auto *plan = new PlanformView;
                plan->setModel(shown.object().value(QStringLiteral("surfaces")).toArray(), g.value(QStringLiteral("cg_x")).toDouble());
                plan->setReport(r);
                plan->setMinimumSize(260, 230);
                auto *power = new ChartView, *ld = new ChartView;
                power->setLabels(tr("Power needed"), tr("airspeed m/s"), tr("W"));
                ld->setLabels(tr("Lift / drag"), tr("airspeed m/s"), tr("L/D"));
                fillAeroCharts(r, power, ld, nullptr, nullptr);
                auto *nums = new QLabel;
                nums->setFont(theme::ui(10));
                nums->setTextFormat(Qt::RichText);
                nums->setWordWrap(true);
                QString h;
                for (int i = 0; i < text.size(); ++i)
                    h += QStringLiteral("<div style='color:%1;margin-bottom:6px'>%2</div>").arg((i == 0 ? theme::kBone : text[i].startsWith(QLatin1Char('!')) ? theme::kWarn : theme::kAcid).name(), text[i].toHtmlEscaped());
                if (r.value(QStringLiteral("warnings")).toArray().isEmpty()) h += QStringLiteral("<div style='color:%1'>■ stable, trims, no warnings</div>").arg(theme::kAcid.name());
                nums->setText(h);
                nums->setMinimumWidth(220);
                bl->addWidget(plan, 3);
                bl->addWidget(power, 3);
                bl->addWidget(ld, 3);
                bl->addWidget(nums, 2);
                box->setMinimumHeight(250);
                terminal_->addBlock(box, tr("vortex lattice · %1 · %2 panels").arg(code).arg(g.value(QStringLiteral("panels")).toInt()), slot);
                blockShown_ = true;
                done(text.join(QLatin1Char('\n')));
            });
        });
        return;
    }
    if (verb == QStringLiteral("cad")) {
        const QString code = arg(1).toUpper();
        if (code.isEmpty()) return done(QStringLiteral("error: cad <CODE>"));
        setUiMode(false);
        openCad(code);
        return done(QStringLiteral("opened %1 in 3D · CAD").arg(code));
    }
    if (verb == QStringLiteral("airfoil")) {
        // airfoil <file.dat> [scale S] [out DIR]: relative paths are from the repository
        if (arg(1).isEmpty()) return done(QStringLiteral("error: airfoil <file.dat> [scale S] [out DIR]"));
        const QDir root(paths::repoRoot());
        const QString file = QFileInfo(root, arg(1)).absoluteFilePath();
        const double scale = kw(QStringLiteral("scale"), 1.0);
        if (!(scale > 0)) return done(QStringLiteral("error: scale must be positive"));
        QStringList args{QStringLiteral("dat"), file, QStringLiteral("--scale"), QString::number(scale, 'g', 10)};
        const QString out = hasKw(QStringLiteral("out")) ? QFileInfo(root, kwStr(QStringLiteral("out"))).absoluteFilePath() : QString();
        if (!out.isEmpty()) args << QStringLiteral("--out") << out;
        if (!uiTerminal_) {
            showTab(kTabDesign);
            design_->openAirfoil(file, scale, out);  // the same file, scale and folder, drawn
        }
        terminal_->setBusy(tr("splitting the airfoil"));
        py::json(this, QStringLiteral("swarmnet.design"), args, [this, done](const QJsonDocument &doc, const QString &err) {
            terminal_->setBusy(QString());
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            const QJsonObject r = doc.object();
            const QJsonObject top = r.value(QStringLiteral("top")).toObject(), bottom = r.value(QStringLiteral("bottom")).toObject();
            done(QStringLiteral("%1: chord %2, thickness %3 %, scale %4\n  top    %5 points -> %6\n  bottom %7 points -> %8")
                     .arg(r.value(QStringLiteral("name")).toString())
                     .arg(r.value(QStringLiteral("chord")).toDouble(), 0, 'g', 6)
                     .arg(100 * r.value(QStringLiteral("thickness")).toDouble(), 0, 'f', 1)
                     .arg(r.value(QStringLiteral("scale")).toDouble(), 0, 'g', 6)
                     .arg(top.value(QStringLiteral("points")).toArray().size())
                     .arg(top.value(QStringLiteral("file")).toString())
                     .arg(bottom.value(QStringLiteral("points")).toArray().size())
                     .arg(bottom.value(QStringLiteral("file")).toString()));
        });
        return;
    }
    if (verb == QStringLiteral("balance")) {
        const QString target = arg(1);
        if (target.isEmpty()) return done(QStringLiteral("error: balance <CODE|file.toml> [rev N] [target PCT]"));
        QStringList args{QStringLiteral("balance"), target};
        const int rev = int(kw(QStringLiteral("rev"), 0));
        if (rev > 0) args << QStringLiteral("--rev") << QString::number(rev);
        if (hasKw(QStringLiteral("target")))
            args << QStringLiteral("--target") << QString::number(kw(QStringLiteral("target"), 10.0) / 100.0, 'f', 3);
        if (!uiTerminal_ && !target.contains(QLatin1Char('/')) && !target.endsWith(QStringLiteral(".toml"), Qt::CaseInsensitive)) {
            showTab(kTabDesign);
            design_->openBalance(target.toUpper());
        }
        terminal_->setBusy(tr("computing weight & balance"));
        py::json(this, QStringLiteral("swarmnet.design"), args, [this, target, done](const QJsonDocument &doc, const QString &err) {
            terminal_->setBusy(QString());
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            const QJsonObject r = doc.object();
            const double mass = r.value(QStringLiteral("mass_kg")).toDouble();
            const double cgMm = r.value(QStringLiteral("cg_x")).toDouble() * 1000.0;
            const double npMm = r.value(QStringLiteral("x_np")).toDouble() * 1000.0;
            const double sm = r.value(QStringLiteral("static_margin")).toDouble() * 100.0;
            QStringList out{
                QStringLiteral("%1: mass %2 kg · CG %3 mm · NP %4 mm · static margin %5%")
                    .arg(target)
                    .arg(mass, 0, 'f', 3)
                    .arg(cgMm, 0, 'f', 1)
                    .arg(npMm, 0, 'f', 1)
                    .arg(sm, 0, 'f', 1),
            };
            const QJsonArray lim = r.value(QStringLiteral("cg_range")).toArray();
            if (lim.size() == 2)
                out << QStringLiteral("safe CG band: %1–%2 mm").arg(lim[0].toDouble() * 1000.0, 0, 'f', 0).arg(lim[1].toDouble() * 1000.0, 0, 'f', 0);
            for (const QJsonValue &fv : r.value(QStringLiteral("fixes")).toArray())
                out << QStringLiteral("fix: ") + fv.toObject().value(QStringLiteral("text")).toString();
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("synth")) {
        // `like CODE`: the mission (and family) of a fleet model, redesigned from scratch
        const QString like = kwStr(QStringLiteral("like")).toUpper();
        const QString family = kwStr(QStringLiteral("family"), like.isEmpty() ? QStringLiteral("flying_wing") : QString()).toLower();
        const double payload = kw(QStringLiteral("payload"), like.isEmpty() ? 0.3 : 0.0);
        const double endur = kw(QStringLiteral("endurance"), 0.0);
        const double range = kw(QStringLiteral("range"), 0.0);
        if (like.isEmpty() && (payload <= 0.0 || (endur <= 0.0 && range <= 0.0)))
            return done(QStringLiteral("error: synth family <fam> payload <kg> endurance <min> [range <km>] [stall <v>] [span <m>] [write <CODE>]"
                                       ", or synth like <CODE> [family <fam>] [write <CODE>]"));
        QStringList args{
            QStringLiteral("synth"),
            QStringLiteral("--starts"), QString::number(std::clamp(int(kw(QStringLiteral("starts"), 1)), 1, 5)),
        };
        if (!like.isEmpty()) args << QStringLiteral("--like") << like;
        if (!family.isEmpty()) args << QStringLiteral("--family") << family;
        if (payload > 0.0) args << QStringLiteral("--payload") << QString::number(payload, 'f', 3);
        if (endur > 0.0) args << QStringLiteral("--endurance") << QString::number(endur, 'f', 1);
        if (range > 0.0) args << QStringLiteral("--range") << QString::number(range, 'f', 1);
        if (hasKw(QStringLiteral("stall"))) args << QStringLiteral("--stall") << QString::number(kw(QStringLiteral("stall"), 11.0), 'f', 2);
        if (hasKw(QStringLiteral("span"))) args << QStringLiteral("--max-span") << QString::number(kw(QStringLiteral("span"), 2.0), 'f', 3);
        const QString mat = kwStr(QStringLiteral("material"));
        if (!mat.isEmpty()) args << QStringLiteral("--material") << mat.toLower();
        const QString obj = kwStr(QStringLiteral("objective"));
        if (!obj.isEmpty()) args << QStringLiteral("--objective") << obj.toLower();
        const QString writeCode = kwStr(QStringLiteral("write")).toUpper();
        if (!writeCode.isEmpty()) args << QStringLiteral("--write") << writeCode;
        terminal_->setBusy(like.isEmpty() ? tr("synthesising %1 aircraft").arg(family) : tr("redesigning %1 for its mission").arg(like));
        py::json(this, QStringLiteral("swarmnet.design"), args, [this, writeCode, done](const QJsonDocument &doc, const QString &err) {
            terminal_->setBusy(QString());
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            const QJsonObject root = doc.object();
            const QJsonArray ranking = root.value(QStringLiteral("ranking")).toArray();
            if (ranking.isEmpty()) return done(QStringLiteral("no synthesis results returned"));
            const QJsonObject best = ranking[0].toObject();
            if (!best.value(QStringLiteral("ok")).toBool())
                return done(QStringLiteral("infeasible: ") + best.value(QStringLiteral("message")).toString());
            const QJsonObject mt = best.value(QStringLiteral("metrics")).toObject();
            const QJsonObject cert = best.value(QStringLiteral("certificate")).toObject();
            const QJsonObject ver = best.value(QStringLiteral("verification")).toObject();
            QStringList out{
                QStringLiteral("optimal %1 (%2): %3 kg · span %4 m · stall %5 m/s · endurance %6 min · L/D %7")
                    .arg(best.value(QStringLiteral("family")).toString(),
                         best.value(QStringLiteral("airfoil")).toString())
                    .arg(mt.value(QStringLiteral("mass_kg")).toDouble(), 0, 'f', 3)
                    .arg(mt.value(QStringLiteral("span_m")).toDouble(), 0, 'f', 2)
                    .arg(mt.value(QStringLiteral("v_stall")).toDouble(), 0, 'f', 1)
                    .arg(mt.value(QStringLiteral("endurance_min")).toDouble(), 0, 'f', 0)
                    .arg(mt.value(QStringLiteral("ld_op")).toDouble(), 0, 'f', 1),
                QStringLiteral("certificate: %1 · fine-mesh VLM: %2")
                    .arg(cert.value(QStringLiteral("verdict")).toString(),
                         ver.value(QStringLiteral("ok")).toBool() ? QStringLiteral("PASS") : QStringLiteral("CHECK")),
            };
            const QString written = root.value(QStringLiteral("written")).toString();
            if (!written.isEmpty() && !writeCode.isEmpty()) {
                out << QStringLiteral("saved %1 (%2) and opened in 3D · CAD").arg(writeCode, written);
                design_->refresh();
                setUiMode(false);
                openCad(writeCode);
            }
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("replay")) {
        // replay: the last manoeuvre flown on the aircraft bench, on its 3D model
        if (uiTerminal_ || !design_->replayLastFlight()) return done(QStringLiteral("error: fly a manoeuvre first (fly <CODE> maneuver M), then replay"));
        showTab(kTabDesign);
        return done(QStringLiteral("replaying the last flight on the 3D model"));
    }
    if (verb == QStringLiteral("fly")) {
        // fly <CODE> [maneuver M] [turbulence X] [speed V] [rev N]: the six-degree-of-freedom
        // simulation; with no manoeuvre, the whole flight-test card. The GUI's Flight test
        // step flies it too, on the aircraft bench.
        const QString code = arg(1).toUpper();
        static const QRegularExpression kCode(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$"));
        if (!kCode.match(code).hasMatch()) return done(QStringLiteral("error: fly <CODE> [maneuver M] [turbulence none|light|moderate|severe] [speed V] [rev N]"));
        static const QStringList kKeys{QStringLiteral("maneuver"), QStringLiteral("turbulence"), QStringLiteral("speed"), QStringLiteral("rev")};
        QString maneuver = kwStr(QStringLiteral("maneuver")).toLower();
        if (maneuver.isEmpty() && !arg(2).isEmpty() && !kKeys.contains(arg(2).toLower())) maneuver = arg(2).toLower();  // fly FWX stall
        const QString turbulence = kwStr(QStringLiteral("turbulence")).toLower();
        static const QStringList kTurb{QStringLiteral("none"), QStringLiteral("light"), QStringLiteral("moderate"), QStringLiteral("severe")};
        if (!turbulence.isEmpty() && !kTurb.contains(turbulence)) return done(QStringLiteral("error: turbulence is none, light, moderate or severe"));
        static const QRegularExpression kManeuver(QStringLiteral("^[a-z][a-z-]{1,30}$"));
        if (!maneuver.isEmpty() && !kManeuver.match(maneuver).hasMatch()) return done(QStringLiteral("error: unknown manoeuvre"));
        const int rev = int(kw(QStringLiteral("rev"), 0));
        QStringList args{maneuver.isEmpty() ? QStringLiteral("flighttest") : QStringLiteral("fly"), code};
        if (rev > 0) args << QStringLiteral("--rev") << QString::number(rev);
        if (!maneuver.isEmpty()) args << QStringLiteral("--maneuver") << maneuver << QStringLiteral("--every") << QStringLiteral("1");
        if (!turbulence.isEmpty()) args << QStringLiteral("--turbulence") << turbulence;
        if (hasKw(QStringLiteral("speed"))) args << QStringLiteral("--speed") << QString::number(kw(QStringLiteral("speed"), 0.0), 'f', 2);
        if (!uiTerminal_) {
            showTab(kTabDesign);
            design_->flightTest(code, maneuver, turbulence, rev);  // and on the bench, with its charts
        }
        terminal_->setBusy(maneuver.isEmpty() ? tr("flying the test card") : tr("flying %1").arg(maneuver));
        py::json(this, QStringLiteral("swarmnet.design"), args, [this, done](const QJsonDocument &doc, const QString &err) {
            terminal_->setBusy(QString());
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            QStringList out;
            for (const QJsonValue &l : doc.object().value(QStringLiteral("lines")).toArray()) out << l.toString();
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("configure")) {
        // configure <CODE> [add KIND] [remove N] [margin PCT] [vh X] [vv Y] [rev N]
        const QString code = arg(1).toUpper();
        static const QRegularExpression kCode(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$"));
        static const QStringList kKinds{QStringLiteral("htail"), QStringLiteral("fin"), QStringLiteral("vtail"), QStringLiteral("canard"), QStringLiteral("winglets")};
        const QString usage = QStringLiteral("error: configure <CODE> [add htail|fin|vtail|canard|winglets] [remove N] [margin PCT] [vh X] [vv Y] [rev N]");
        if (!kCode.match(code).hasMatch()) return done(usage);
        QStringList ops;
        const QString kind = kwStr(QStringLiteral("add")).toLower();
        if (!kind.isEmpty()) {
            if (!kKinds.contains(kind)) return done(usage);
            ops << QStringLiteral("--add") << kind;
        }
        if (hasKw(QStringLiteral("remove"))) ops << QStringLiteral("--remove") << QString::number(int(kw(QStringLiteral("remove"), 0)));
        for (const auto &[k, flag] : {std::pair{QStringLiteral("margin"), QStringLiteral("--margin")}, std::pair{QStringLiteral("vh"), QStringLiteral("--vh")},
                                      std::pair{QStringLiteral("vv"), QStringLiteral("--vv")}})
            if (hasKw(k)) ops << flag << QString::number(kw(k, 0.0), 'g', 6);
        const int rev = int(kw(QStringLiteral("rev"), 0));
        QStringList args{QStringLiteral("configure"), code, QStringLiteral("--json")};
        if (rev > 0) args << QStringLiteral("--rev") << QString::number(rev);
        if (!ops.isEmpty() && !uiTerminal_) {
            showTab(kTabDesign);
            design_->configure(code, ops, rev);
        }
        py::json(this, QStringLiteral("swarmnet.design"), args + ops, [this, done, ops](const QJsonDocument &doc, const QString &err) {
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            QStringList out;
            for (const QJsonValue &l : doc.object().value(QStringLiteral("lines")).toArray()) out << l.toString();
            if (!ops.isEmpty() && !uiTerminal_) out << tr("on the 3D model, unsaved: Save revision keeps it");
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("loads")) {
        // loads <CODE> [g N] [rev N]: the wing's loads and the spar's margin (read-only)
        const QString code = arg(1).toUpper();
        static const QRegularExpression kCode(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$"));
        if (!kCode.match(code).hasMatch()) return done(QStringLiteral("error: loads <CODE> [g N] [rev N]"));
        QStringList args{QStringLiteral("loads"), code, QStringLiteral("--json")};
        const double g = kw(QStringLiteral("g"), 0);
        if (g > 0) args << QStringLiteral("--load-factor") << QString::number(g);
        const int rev = int(kw(QStringLiteral("rev"), 0));
        if (rev > 0) args << QStringLiteral("--rev") << QString::number(rev);
        py::json(this, QStringLiteral("swarmnet.design"), args, [done](const QJsonDocument &doc, const QString &err) {
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            QStringList out;
            for (const QJsonValue &l : doc.object().value(QStringLiteral("lines")).toArray()) out << l.toString();
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("mission")) {
        // mission <CODE> [hold|clear] [rev N]: the [mission]'s requirements; hold (to today's
        // figures) or clear it on the 3D model, unsaved
        const QString code = arg(1).toUpper();
        static const QRegularExpression kCode(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$"));
        QString op = arg(2).toLower();
        if (op == QStringLiteral("rev")) op.clear();
        if (!kCode.match(code).hasMatch() || (!op.isEmpty() && op != QStringLiteral("hold") && op != QStringLiteral("clear")))
            return done(QStringLiteral("error: mission <CODE> [hold|clear] [rev N]"));
        const int rev = int(kw(QStringLiteral("rev"), 0));
        QStringList args{QStringLiteral("mission"), code, QStringLiteral("--json")};
        if (rev > 0) args << QStringLiteral("--rev") << QString::number(rev);
        const QStringList ops = op.isEmpty() ? QStringList{} : QStringList{op == QStringLiteral("hold") ? QStringLiteral("--from-design") : QStringLiteral("--clear")};
        if (!ops.isEmpty() && !uiTerminal_) {
            showTab(kTabDesign);
            design_->configure(code, QStringList{QStringLiteral("mission")} + ops, rev);
        }
        py::json(this, QStringLiteral("swarmnet.design"), args + ops, [this, done, ops](const QJsonDocument &doc, const QString &err) {
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            QStringList out;
            for (const QJsonValue &l : doc.object().value(QStringLiteral("lines")).toArray()) out << l.toString();
            if (!ops.isEmpty() && !uiTerminal_) out << tr("on the 3D model, unsaved: Save revision keeps it");
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("tune")) {
        // tune <CODE> [endurance|range|glide|stall] [rev N]: the optimiser on the design; in the
        // app it runs on the 3D model (unsaved, its result under the analysis), else here
        const QString code = arg(1).toUpper();
        static const QRegularExpression kCode(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$"));
        static const QStringList kGoals{QStringLiteral("endurance"), QStringLiteral("range"), QStringLiteral("glide"), QStringLiteral("stall")};
        QString goal = arg(2).toLower();
        if (goal.isEmpty() || goal == QStringLiteral("rev")) goal = QStringLiteral("endurance");
        if (!kCode.match(code).hasMatch() || !kGoals.contains(goal))
            return done(QStringLiteral("error: tune <CODE> [endurance|range|glide|stall] [rev N]"));
        const int rev = int(kw(QStringLiteral("rev"), 0));
        if (!uiTerminal_) {
            showTab(kTabDesign);
            design_->configure(code, {QStringLiteral("tune"), QStringLiteral("--objective"), goal}, rev);
            return done(tr("tuning %1 for %2 on the 3D model (SHAPE · 3D); the result shows under its analysis, unsaved: Save revision keeps it")
                            .arg(code, goal));
        }
        QStringList args{QStringLiteral("tune"), code, QStringLiteral("--objective"), goal, QStringLiteral("--json")};
        if (rev > 0) args << QStringLiteral("--rev") << QString::number(rev);
        py::json(this, QStringLiteral("swarmnet.design"), args, [done](const QJsonDocument &doc, const QString &err) {
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            QStringList out;
            for (const QJsonValue &l : doc.object().value(QStringLiteral("lines")).toArray()) out << l.toString();
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("gear")) {
        // gear <CODE> [tricycle|taildragger|none] [rev N]: the landing gear's checks; with a
        // layout, the new gear on the 3D model (unsaved: Save revision keeps it)
        const QString code = arg(1).toUpper();
        static const QRegularExpression kCode(QStringLiteral("^[A-Z][A-Z0-9]{1,7}$"));
        static const QStringList kKinds{QStringLiteral("tricycle"), QStringLiteral("taildragger"), QStringLiteral("none")};
        QString kind = arg(2).toLower();
        if (kind == QStringLiteral("tail-dragger")) kind = QStringLiteral("taildragger");
        if (kind == QStringLiteral("rev")) kind.clear();
        if (!kCode.match(code).hasMatch() || (!kind.isEmpty() && !kKinds.contains(kind)))
            return done(QStringLiteral("error: gear <CODE> [tricycle|taildragger|none] [rev N]"));
        const int rev = int(kw(QStringLiteral("rev"), 0));
        QStringList args{QStringLiteral("gear"), code, QStringLiteral("--json")};
        if (rev > 0) args << QStringLiteral("--rev") << QString::number(rev);
        if (!kind.isEmpty()) args << QStringLiteral("--layout") << kind;
        if (!kind.isEmpty() && !uiTerminal_) {
            showTab(kTabDesign);
            design_->layoutGear(code, kind, rev);
        }
        py::json(this, QStringLiteral("swarmnet.design"), args, [this, done, kind](const QJsonDocument &doc, const QString &err) {
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            QStringList out;
            for (const QJsonValue &l : doc.object().value(QStringLiteral("lines")).toArray()) out << l.toString();
            if (!kind.isEmpty() && !uiTerminal_) out << tr("on the 3D model, unsaved: Save revision keeps it");
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("flighttest")) {
        const QString target = arg(1);
        if (target.isEmpty()) return done(QStringLiteral("error: flighttest <CODE|file.toml> [rev N] [alt M]"));
        QStringList args{target};
        const int rev = int(kw(QStringLiteral("rev"), 0));
        if (rev > 0) args << QStringLiteral("--rev") << QString::number(rev);
        if (hasKw(QStringLiteral("alt"))) args << QStringLiteral("--alt") << QString::number(kw(QStringLiteral("alt"), 0.0), 'f', 0);
        terminal_->setBusy(tr("running V-n & 6-DoF flight qualification"));
        py::json(this, QStringLiteral("swarmnet.design.envelope"), args, [this, target, done](const QJsonDocument &doc, const QString &err) {
            terminal_->setBusy(QString());
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            const QJsonObject r = doc.object();
            const QJsonObject sp = r.value(QStringLiteral("speeds_mps")).toObject();
            const QJsonObject mn = r.value(QStringLiteral("maneuver")).toObject();
            const QJsonObject ld = r.value(QStringLiteral("loads")).toObject();
            QStringList out{
                QStringLiteral("%1 [%2]: Vs %3 · Va %4 · Vc %5 · Vd %6 m/s")
                    .arg(target, r.value(QStringLiteral("overall")).toString())
                    .arg(sp.value(QStringLiteral("v_stall")).toDouble(), 0, 'f', 1)
                    .arg(sp.value(QStringLiteral("v_maneuver")).toDouble(), 0, 'f', 1)
                    .arg(sp.value(QStringLiteral("v_cruise")).toDouble(), 0, 'f', 1)
                    .arg(sp.value(QStringLiteral("v_dive")).toDouble(), 0, 'f', 1),
                QStringLiteral("climb %1 m/s (%2°) · max bank %3° · gust %4 g · root BM %5 N·m")
                    .arg(mn.value(QStringLiteral("max_climb_mps")).toDouble(), 0, 'f', 1)
                    .arg(mn.value(QStringLiteral("max_climb_deg")).toDouble(), 0, 'f', 1)
                    .arg(mn.value(QStringLiteral("max_sustained_bank_deg")).toDouble(), 0, 'f', 1)
                    .arg(ld.value(QStringLiteral("n_gust_cruise")).toDouble(), 0, 'f', 2)
                    .arg(ld.value(QStringLiteral("root_bending_nm")).toDouble(), 0, 'f', 1),
            };
            for (const QJsonValue &cv : r.value(QStringLiteral("checks")).toArray()) {
                const QJsonObject c = cv.toObject();
                out << QStringLiteral("[%1] %2: %3")
                           .arg(c.value(QStringLiteral("status")).toString(),
                                c.value(QStringLiteral("check")).toString(),
                                c.value(QStringLiteral("detail")).toString());
            }
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("electronics")) {
        const QString target = arg(1);
        if (target.isEmpty())
            return done(QStringLiteral("error: electronics <CODE|file.toml> [rev N] [autopilot ardupilot|px4] [redundancy auto|minimal|standard|dual] [export]"));
        QStringList args{target};
        const int rev = int(kw(QStringLiteral("rev"), 0));
        if (rev > 0) args << QStringLiteral("--rev") << QString::number(rev);
        const QString ap = kwStr(QStringLiteral("autopilot")).toLower();
        if (ap == QStringLiteral("ardupilot") || ap == QStringLiteral("px4")) args << QStringLiteral("--autopilot") << ap;
        const QString red = kwStr(QStringLiteral("redundancy")).toLower();
        if (red == QStringLiteral("auto") || red == QStringLiteral("minimal") || red == QStringLiteral("standard")
            || red == QStringLiteral("dual"))
            args << QStringLiteral("--redundancy") << red;
        bool doExport = false;
        for (int i = 2; i < t.size(); ++i) {
            if (t[i].compare(QStringLiteral("export"), Qt::CaseInsensitive) == 0) doExport = true;
        }
        QString exportDir;
        if (doExport) {
            QString stem = QFileInfo(target).completeBaseName().toUpper();
            stem.remove(QRegularExpression(QStringLiteral("[^A-Z0-9_-]")));
            if (stem.isEmpty()) stem = QStringLiteral("MODEL");
            exportDir = QStringLiteral("out/electronics/") + stem;
            args << QStringLiteral("--export-dir") << exportDir;
        }
        if (!uiTerminal_ && !target.contains(QLatin1Char('/')) && !target.endsWith(QStringLiteral(".toml"), Qt::CaseInsensitive)) {
            showTab(kTabDesign);
            design_->openElectronics(target.toUpper());
        }
        terminal_->setBusy(tr("generating electronics, pinout & 3D harness"));
        py::json(this, QStringLiteral("swarmnet.design.electronics"), args, [this, exportDir, done](const QJsonDocument &doc, const QString &err) {
            terminal_->setBusy(QString());
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            const QJsonObject r = doc.object();
            const QJsonObject sm = r.value(QStringLiteral("summary")).toObject();
            const QJsonObject pk = r.value(QStringLiteral("pack")).toObject();
            QStringList out{
                QStringLiteral("%1 (%2 · %3): %4S %5 Ah %6 (%7 V) · peak %8 A (%9 C)")
                    .arg(r.value(QStringLiteral("codename")).toString(),
                         r.value(QStringLiteral("autopilot")).toString().toUpper(),
                         r.value(QStringLiteral("redundancy")).toString())
                    .arg(pk.value(QStringLiteral("cells")).toInt())
                    .arg(pk.value(QStringLiteral("capacity_ah")).toDouble(), 0, 'f', 2)
                    .arg(pk.value(QStringLiteral("chemistry")).toString().toUpper())
                    .arg(pk.value(QStringLiteral("nominal_v")).toDouble(), 0, 'f', 1)
                    .arg(pk.value(QStringLiteral("peak_current_a")).toDouble(), 0, 'f', 1)
                    .arg(pk.value(QStringLiteral("peak_c_rate")).toDouble(), 0, 'f', 1),
                QStringLiteral("avionics %1 W (peak %2 W) · electronics %3 g (harness %4 g) · %5 devices · %6 wire runs")
                    .arg(sm.value(QStringLiteral("avionics_cruise_w")).toDouble(), 0, 'f', 1)
                    .arg(sm.value(QStringLiteral("avionics_peak_w")).toDouble(), 0, 'f', 1)
                    .arg(sm.value(QStringLiteral("electronics_mass_g")).toDouble(), 0, 'f', 0)
                    .arg(sm.value(QStringLiteral("harness_mass_g")).toDouble(), 0, 'f', 0)
                    .arg(sm.value(QStringLiteral("device_count")).toInt())
                    .arg(sm.value(QStringLiteral("wire_count")).toInt()),
            };
            for (const QJsonValue &rv : r.value(QStringLiteral("rails")).toArray()) {
                const QJsonObject rail = rv.toObject();
                out << QStringLiteral("rail %1 (%2 V): peak %3 A / %4 A (%5% margin) · %6")
                           .arg(rail.value(QStringLiteral("name")).toString())
                           .arg(rail.value(QStringLiteral("voltage_v")).toDouble(), 0, 'f', 1)
                           .arg(rail.value(QStringLiteral("peak_a")).toDouble(), 0, 'f', 1)
                           .arg(rail.value(QStringLiteral("rated_a")).toDouble(), 0, 'f', 0)
                           .arg(rail.value(QStringLiteral("headroom_pct")).toDouble(), 0, 'f', 0)
                           .arg(rail.value(QStringLiteral("regulator")).toString());
            }
            for (const QJsonValue &fv : r.value(QStringLiteral("findings")).toArray()) {
                const QJsonObject f = fv.toObject();
                out << QStringLiteral("[%1] %2: %3")
                           .arg(f.value(QStringLiteral("level")).toString().toUpper(),
                                f.value(QStringLiteral("code")).toString(),
                                f.value(QStringLiteral("text")).toString());
            }
            if (!exportDir.isEmpty())
                out << QStringLiteral("exported SVG schematic, KiCad .net, CSV BOM, JSON & .param to %1").arg(exportDir);
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("build")) {
        const QString cfg = kwStr(QStringLiteral("config"), QStringLiteral("conventional")).toLower();
        const QString code = kwStr(QStringLiteral("code")).toUpper();
        const double span = kw(QStringLiteral("span"), 0.0);
        if (code.isEmpty() || span <= 0.0)
            return done(QStringLiteral("error: build config <cfg> code <CODE> span <m> [payload kg] [battery wh] [airfoil f] [material m] [margin pct]"));
        QStringList args{
            QStringLiteral("--config"), cfg,
            QStringLiteral("--code"), code,
            QStringLiteral("--span"), QString::number(span, 'f', 3),
            QStringLiteral("--write"),
        };
        if (hasKw(QStringLiteral("payload"))) args << QStringLiteral("--payload") << QString::number(kw(QStringLiteral("payload"), 0.4), 'f', 3);
        if (hasKw(QStringLiteral("battery"))) args << QStringLiteral("--battery-wh") << QString::number(kw(QStringLiteral("battery"), 90.0), 'f', 1);
        const QString foil = kwStr(QStringLiteral("airfoil"));
        if (!foil.isEmpty()) args << QStringLiteral("--airfoil") << foil.toLower();
        const QString mat = kwStr(QStringLiteral("material"));
        if (!mat.isEmpty()) args << QStringLiteral("--material") << mat.toLower();
        if (hasKw(QStringLiteral("margin"))) args << QStringLiteral("--margin") << QString::number(kw(QStringLiteral("margin"), 10.0) / 100.0, 'f', 3);
        terminal_->setBusy(tr("composing & VLM-balancing %1 (%2)").arg(code, cfg));
        py::json(this, QStringLiteral("swarmnet.design.composer"), args, [this, code, done](const QJsonDocument &doc, const QString &err) {
            terminal_->setBusy(QString());
            if (doc.isNull()) return done(QStringLiteral("error: ") + err.section(QLatin1Char('\n'), -1));
            const QJsonObject r = doc.object();
            if (!r.value(QStringLiteral("ok")).toBool()) {
                QStringList errs;
                for (const QJsonValue &ev : r.value(QStringLiteral("errors")).toArray()) errs << ev.toString();
                return done(QStringLiteral("build failed: ") + errs.join(QStringLiteral("; ")));
            }
            QStringList out{
                QStringLiteral("built %1 (%2): %3 kg · span %4 m · SM %5% · stall %6 m/s · L/D %7 · endurance %8 min (%9)")
                    .arg(code, r.value(QStringLiteral("config")).toString())
                    .arg(r.value(QStringLiteral("mass_kg")).toDouble(), 0, 'f', 2)
                    .arg(r.value(QStringLiteral("span_m")).toDouble(), 0, 'f', 2)
                    .arg(r.value(QStringLiteral("static_margin")).toDouble() * 100.0, 0, 'f', 1)
                    .arg(r.value(QStringLiteral("v_stall")).toDouble(), 0, 'f', 1)
                    .arg(r.value(QStringLiteral("ld_max")).toDouble(), 0, 'f', 1)
                    .arg(r.value(QStringLiteral("endurance_min")).toDouble(), 0, 'f', 0)
                    .arg(r.value(QStringLiteral("balance_status")).toString()),
            };
            const QString written = r.value(QStringLiteral("written")).toString();
            if (!written.isEmpty()) {
                out << QStringLiteral("saved %1 and opened in 3D · CAD").arg(written);
                design_->refresh();
                setUiMode(false);
                openCad(code);
            }
            done(out.join(QLatin1Char('\n')));
        });
        return;
    }
    if (verb == QStringLiteral("layer")) {
        const QString l = arg(1).toLower();
        if (!QStringList{QStringLiteral("none"), QStringLiteral("sim"), QStringLiteral("satellite")}.contains(l)) return done(QStringLiteral("error: layer none|sim|satellite"));
        setImagery(l);
        return done(QStringLiteral("map imagery: %1").arg(l));
    }
    if (verb == QStringLiteral("truth") || verb == QStringLiteral("sweep")) {
        const bool on = arg(1).toLower() != QStringLiteral("off");
        (verb == QStringLiteral("truth") ? truthAct_ : sweepAct_)->setChecked(on);
        return done(QStringLiteral("%1 %2").arg(verb, on ? QStringLiteral("on") : QStringLiteral("off")));
    }
    if (verb == QStringLiteral("login")) {
        showLogin();
        return done(api_.loggedIn() ? QStringLiteral("logged in as %1 (%2)").arg(api_.user(), api_.role()) : QStringLiteral("not logged in"));
    }
    if (verb == QStringLiteral("logout")) {
        api_.logout();
        updateControls();
        return done(QStringLiteral("logged out"));
    }
    if (verb == QStringLiteral("agent")) {
        if (fromAgent) return done(QStringLiteral("error: agent settings are for the operator only"));
        const QString sub = arg(1).toLower();
        QSettings st;
        if (sub == QStringLiteral("start")) {
            server_->ensure([done](bool ok, const QString &msg) { done(ok ? (msg.isEmpty() ? QStringLiteral("model server already up") : msg) : QStringLiteral("error: ") + msg); });
            return;
        }
        if (sub == QStringLiteral("stop")) {
            server_->stop();
            return done(QString());
        }
        if (sub == QStringLiteral("server")) {
            const QString cmd = t.mid(2).join(QLatin1Char(' '));
            server_->setCommand(cmd == QStringLiteral("auto") ? QString() : cmd);
            st.setValue(QStringLiteral("agent/server"), server_->command());
            const QString r = server_->resolvedCommand();
            return done(cmd.isEmpty() ? tr("model server command: %1").arg(r.isEmpty() ? tr("none found (install Ollama, or agent server <command>)") : r)
                                      : tr("model server command: %1").arg(r.isEmpty() ? tr("auto (none found)") : r));
        }
        if (sub == QStringLiteral("idle")) {
            server_->setIdleMinutes(arg(2).toInt());
            st.setValue(QStringLiteral("agent/idle"), server_->idleMinutes());
            return done(server_->idleMinutes() ? tr("a model server the app started stops after %1 min without use").arg(server_->idleMinutes())
                                               : tr("idle stop off: the model server runs until agent stop or the app closes"));
        }
        if (sub == QStringLiteral("status")) {
            const QString r = server_->resolvedCommand();
            return done(tr("%1 · %2 @ %3 · server command: %4 · idle stop: %5 · auto-approve %6")
                            .arg(server_->stateText(), agent_->model(), agent_->endpoint().toString(), r.isEmpty() ? tr("none found") : r,
                                 server_->idleMinutes() ? tr("%1 min").arg(server_->idleMinutes()) : tr("off"), autoApprove_ ? tr("on") : tr("off")));
        }
        if (sub == QStringLiteral("on") || sub == QStringLiteral("off")) {
            terminal_->setAgentMode(sub == QStringLiteral("on"));
            st.setValue(QStringLiteral("agent/on"), sub == QStringLiteral("on"));
            if (sub == QStringLiteral("on")) startModel(false);
            return done(sub == QStringLiteral("on") ? QStringLiteral("agent mode: plain text goes to the model (/command runs a command)") : QStringLiteral("manual mode"));
        }
        if (sub == QStringLiteral("url") && !arg(2).isEmpty()) {
            agent_->setEndpoint(QUrl(arg(2)));
            server_->setEndpoint(QUrl(arg(2)));
            st.setValue(QStringLiteral("agent/url"), arg(2));
            refreshAgentLabel();
            return done(QStringLiteral("agent endpoint %1").arg(arg(2)));
        }
        if (sub == QStringLiteral("model") && !arg(2).isEmpty()) {
            agent_->setModel(arg(2));
            server_->setModel(arg(2));
            st.setValue(QStringLiteral("agent/model"), arg(2));
            refreshAgentLabel();
            return done(QStringLiteral("agent model %1").arg(arg(2)));
        }
        if (sub == QStringLiteral("auto")) {
            autoApprove_ = arg(2).toLower() == QStringLiteral("on");
            st.setValue(QStringLiteral("agent/auto"), autoApprove_);
            refreshAgentLabel();
            return done(autoApprove_ ? QStringLiteral("auto-approve ON: the agent acts without asking (declaring a drone lost still asks)")
                                     : QStringLiteral("auto-approve off: acting commands wait for your y/n"));
        }
        if (sub == QStringLiteral("reset")) {
            agent_->reset();
            confirms_.clear();
            return done(QStringLiteral("agent conversation cleared"));
        }
        if (sub == QStringLiteral("models")) {
            agent_->listModels([done, this](const QStringList &names, const QString &err) {
                done(err.isEmpty() ? QStringLiteral("models at %1: %2").arg(agent_->endpoint().toString(), names.join(QStringLiteral(", ")))
                                   : QStringLiteral("error: %1 (%2)").arg(agent_->endpoint().toString(), err));
            });
            return;
        }
        return done(QStringLiteral("agent: %1 at %2, auto-approve %3 · agent on|off|url|model|models|auto|reset")
                        .arg(agent_->model(), agent_->endpoint().toString(), autoApprove_ ? QStringLiteral("on") : QStringLiteral("off")));
    }
    done(QStringLiteral("error: unknown command %1 (help lists them)").arg(verb));
}

void MainWindow::runStartup(const QString &commands, const QUrl &agentUrl, const QString &agentModel, const QString &ask,
                            const QString &type) {
    if (agentUrl.isValid() && !agentUrl.isEmpty()) agent_->setEndpoint(agentUrl), server_->setEndpoint(agentUrl);
    if (!agentModel.isEmpty()) agent_->setModel(agentModel), server_->setModel(agentModel);
    refreshAgentLabel();
    if (!type.isEmpty()) QTimer::singleShot(2500, this, [this, type]() { terminal_->setInput(type); });
    QTimer::singleShot(1500, this, [this, commands, ask]() {
        for (const QString &c : commands.split(QLatin1Char(';'), Qt::SkipEmptyParts)) onTerminalLine(c.trimmed());
        if (!ask.isEmpty()) {
            terminal_->setAgentMode(true);
            onTerminalLine(ask);
        }
    });
}
