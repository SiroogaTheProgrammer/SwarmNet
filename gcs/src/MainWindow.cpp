#include "MainWindow.h"

#include "CodeEditor.h"
#include "LoginDialog.h"
#include "MapView.h"
#include "Paths.h"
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
#include <QJsonArray>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QSplitter>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QToolBar>
#include <QVBoxLayout>

namespace {
const char *kLevel[] = {"NOMINAL", "DEGRADED", "LOST"};
QColor sevColor(const QString &sev) {
    return sev == QStringLiteral("critical") ? QColor(255, 107, 107)
           : sev == QStringLiteral("warning") ? QColor(255, 179, 71)
                                              : QColor(190, 205, 220);
}
}  // namespace

MainWindow::MainWindow() {
    setWindowTitle(tr("SwarmNet Ground Control %1").arg(QStringLiteral(GCS_VERSION)));
    const QString saved = QSettings().value(QStringLiteral("serverUrl")).toString();
    if (!saved.isEmpty()) api_.setBaseUrl(QUrl(saved));

    auto *tabs = new QTabWidget;
    tabs->addTab(buildOperations(), tr("Operations"));
    releases_ = new ReleasePanel(&api_);
    tabs->addTab(releases_, tr("Drone software"));
    code_ = new CodeEditor;
    tabs->addTab(code_, tr("Code"));
    selfUpdate_ = new SelfUpdatePanel;
    tabs->addTab(selfUpdate_, tr("App update"));
    backendLog_ = new QPlainTextEdit;
    backendLog_->setReadOnly(true);
    backendLog_->setMaximumBlockCount(3000);
    tabs->addTab(backendLog_, tr("Backend log"));
    setCentralWidget(tabs);
    buildToolbar();
    statusLabel_ = new QLabel(tr("Not connected"));
    statusBar()->addPermanentWidget(statusLabel_);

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
    resize(1500, 900);
    updateControls();
}

void MainWindow::buildToolbar() {
    auto *tb = addToolBar(tr("Main"));
    tb->setMovable(false);
    scenario_ = new QComboBox;
    for (const QString &f : QDir(paths::repoRoot() + QStringLiteral("/scenarios")).entryList({QStringLiteral("swarm_*.toml")}))
        scenario_->addItem(f.chopped(5), QStringLiteral("scenarios/") + f);
    scenario_->setCurrentText(QSettings().value(QStringLiteral("scenario"), QStringLiteral("swarm_cyber")).toString());
    speed_ = new QDoubleSpinBox;
    speed_->setRange(0.5, 50);
    speed_->setValue(5);
    speed_->setSuffix(QStringLiteral("×"));
    speed_->setToolTip(tr("Simulated seconds per real second"));
    tb->addWidget(new QLabel(tr(" Scenario ")));
    tb->addWidget(scenario_);
    tb->addWidget(speed_);
    tb->addAction(tr("Start backend"), this, &MainWindow::startBackend);
    tb->addAction(tr("Stop backend"), this, [this]() { backend_.stop(); });
    tb->addSeparator();
    loginAct_ = tb->addAction(tr("Log in…"), this, &MainWindow::showLogin);
    logoutAct_ = tb->addAction(tr("Log out"), this, [this]() {
        api_.logout();
        updateControls();
    });
    tb->addSeparator();
    truthAct_ = tb->addAction(tr("Truth view"));
    truthAct_->setCheckable(true);
    truthAct_->setToolTip(tr("Simulation only: show true positions and threats (an operator never has these)"));
    connect(truthAct_, &QAction::toggled, this, [this](bool on) { map_->setTruth(on); });
    pauseAct_ = tb->addAction(tr("Pause"));
    pauseAct_->setCheckable(true);
    connect(pauseAct_, &QAction::toggled, this, [this](bool on) { api_.pause(on, nullptr); });
}

QWidget *MainWindow::buildOperations() {
    map_ = new MapView;
    connect(map_, &MapView::droneClicked, this, [this](int id) {
        selected_ = id;
        updateControls();
    });
    connect(map_, &MapView::pointPicked, this, [this](QPointF w) {
        picked_ = w;
        havePicked_ = true;
        cmdMsg_->setText(tr("Point (%1, %2) picked for Investigate").arg(qRound(w.x())).arg(qRound(w.y())));
        updateControls();
    });

    fleet_ = new QTableWidget(0, 7);
    fleet_->setHorizontalHeaderLabels({tr("Drone"), tr("Nav"), tr("Link"), tr("Task"), tr("Battery"), tr("Software"), tr("Status")});
    fleet_->horizontalHeader()->setStretchLastSection(true);
    fleet_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    fleet_->verticalHeader()->hide();
    fleet_->setSelectionBehavior(QAbstractItemView::SelectRows);
    fleet_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    connect(fleet_, &QTableWidget::cellClicked, this, [this](int row, int) {
        selected_ = fleet_->item(row, 0)->data(Qt::UserRole).toInt();
        map_->setSelected(selected_);
        updateControls();
    });

    selLabel_ = new QLabel(tr("Select a drone on the map or in the table"));
    rtbBtn_ = new QPushButton(tr("Return to base"));
    resumeBtn_ = new QPushButton(tr("Resume"));
    investigateBtn_ = new QPushButton(tr("Investigate point"));
    investigateBtn_->setToolTip(tr("Right-click the map to pick the point"));
    lostBtn_ = new QPushButton(tr("Declare lost"));
    lostBtn_->setStyleSheet(QStringLiteral("QPushButton:enabled { color: #ff6b6b; }"));
    cmdMsg_ = new QLabel;
    cmdMsg_->setWordWrap(true);
    connect(rtbBtn_, &QPushButton::clicked, this, [this]() { sendCommand(QStringLiteral("rtb")); });
    connect(resumeBtn_, &QPushButton::clicked, this, [this]() { sendCommand(QStringLiteral("resume")); });
    connect(investigateBtn_, &QPushButton::clicked, this, [this]() { sendCommand(QStringLiteral("investigate")); });
    connect(lostBtn_, &QPushButton::clicked, this, [this]() {
        if (QMessageBox::question(this, tr("Declare lost"),
                                  tr("Declare D%1 lost? It is removed from the quorum and, on a secure mesh, its keys "
                                     "are revoked.").arg(selected_)) == QMessageBox::Yes)
            sendCommand(QStringLiteral("declare_lost"));
    });
    auto *cmdBox = new QGroupBox(tr("Commands"));
    auto *cg = new QGridLayout(cmdBox);
    cg->addWidget(selLabel_, 0, 0, 1, 2);
    cg->addWidget(rtbBtn_, 1, 0);
    cg->addWidget(resumeBtn_, 1, 1);
    cg->addWidget(investigateBtn_, 2, 0);
    cg->addWidget(lostBtn_, 2, 1);
    cg->addWidget(cmdMsg_, 3, 0, 1, 2);

    tasks_ = new QListWidget;
    approveBtn_ = new QPushButton(tr("Approve"));
    rejectBtn_ = new QPushButton(tr("Reject"));
    connect(approveBtn_, &QPushButton::clicked, this, [this]() { decideSelectedTask(true); });
    connect(rejectBtn_, &QPushButton::clicked, this, [this]() { decideSelectedTask(false); });
    connect(tasks_, &QListWidget::currentRowChanged, this, &MainWindow::updateControls);
    auto *taskBox = new QGroupBox(tr("Task requests from missions"));
    auto *tl = new QGridLayout(taskBox);
    tl->addWidget(tasks_, 0, 0, 1, 2);
    tl->addWidget(approveBtn_, 1, 0);
    tl->addWidget(rejectBtn_, 1, 1);

    events_ = new QListWidget;
    audit_ = new QListWidget;
    auto *logs = new QTabWidget;
    logs->addTab(events_, tr("Events"));
    logs->addTab(audit_, tr("Audit log"));

    auto *right = new QSplitter(Qt::Vertical);
    right->addWidget(fleet_);
    right->addWidget(cmdBox);
    right->addWidget(taskBox);
    right->addWidget(logs);
    right->setStretchFactor(0, 2);
    right->setStretchFactor(3, 2);
    auto *split = new QSplitter;
    split->addWidget(map_);
    split->addWidget(right);
    split->setStretchFactor(0, 3);
    split->setStretchFactor(1, 2);
    split->setSizes({880, 620});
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
    if (st.contains(QStringLiteral("meta"))) map_->setStatic(st.value(QStringLiteral("meta")).toObject(), st.value(QStringLiteral("static")).toObject());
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
        const QString status = t.value(QStringLiteral("status")).toString();
        auto *item = new QListWidgetItem(QStringLiteral("#%1 [%2] %3: %4").arg(t.value(QStringLiteral("id")).toInt())
                                             .arg(status, t.value(QStringLiteral("capability")).toString(),
                                                  t.value(QStringLiteral("reason")).toString()));
        item->setData(Qt::UserRole, t.value(QStringLiteral("id")).toInt());
        item->setData(Qt::UserRole + 1, status == QStringLiteral("pending"));
        if (status != QStringLiteral("pending")) item->setForeground(QColor(120, 135, 150));
        tasks_->addItem(item);
    }
    if (keep >= 0 && keep < tasks_->count()) tasks_->setCurrentRow(keep);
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
        if (!ok) item->setForeground(QColor(255, 107, 107));
        audit_->addItem(item);
    }
    releases_->setCampaigns(st.value(QStringLiteral("campaigns")).toArray());
    pauseAct_->blockSignals(true);
    pauseAct_->setChecked(st.value(QStringLiteral("paused")).toBool());
    pauseAct_->blockSignals(false);
    statusLabel_->setText(tr("%1 (%2) · t = %3 s%4").arg(api_.user(), api_.role())
                              .arg(st.value(QStringLiteral("t")).toDouble(), 0, 'f', 1)
                              .arg(st.value(QStringLiteral("done")).toBool() ? tr(" · finished") : QString()));
}

void MainWindow::updateFleet(const QJsonObject &frame, const QJsonArray &fleet) {
    QHash<int, QJsonObject> extra;
    for (const QJsonValue &v : fleet) extra.insert(v.toObject().value(QStringLiteral("node")).toInt(), v.toObject());
    const QJsonArray drones = frame.value(QStringLiteral("d")).toArray();
    fleet_->setRowCount(drones.size());
    for (int r = 0; r < drones.size(); ++r) {
        const QJsonObject d = drones[r].toObject();
        const int id = d.value(QStringLiteral("id")).toInt();
        const QJsonObject x = extra.value(id);
        const bool alive = d.value(QStringLiteral("alive")).toInt() == 1;
        QStringList status;
        if (!alive || x.value(QStringLiteral("lost")).toBool()) status << tr("LOST");
        if (d.value(QStringLiteral("liar")).toBool()) status << tr("LIAR");
        if (x.value(QStringLiteral("maintenance_due")).toBool()) status << tr("service due");
        if (x.value(QStringLiteral("battery_low")).toBool()) status << tr("battery low");
        const QString mode = d.value(QStringLiteral("mode")).toString();
        if (mode == QStringLiteral("rtb") || mode == QStringLiteral("investigate")) status << mode.toUpper();
        QStringList secs;
        for (const QJsonValue &s : d.value(QStringLiteral("gsec")).toArray()) secs << QStringLiteral("S%1").arg(s.toInt());
        const QJsonValue hops = d.value(QStringLiteral("hops"));
        const QStringList cells{QStringLiteral("D%1%2").arg(id).arg(d.value(QStringLiteral("lead")).toInt() && d.value(QStringLiteral("quorum")).toInt() ? QStringLiteral(" ★") : QString()),
                                QString::fromLatin1(kLevel[std::clamp(d.value(QStringLiteral("lvl")).toInt(), 0, 2)]),
                                hops.isNull() ? tr("no link") : tr("%1 hop(s)").arg(hops.toInt()),
                                secs.join(QLatin1Char(' ')),
                                QStringLiteral("%1 %").arg(qRound(d.value(QStringLiteral("bat")).toDouble() * 100)),
                                d.value(QStringLiteral("sw")).toString(),
                                status.join(QStringLiteral(", "))};
        for (int c = 0; c < cells.size(); ++c) {
            auto *item = new QTableWidgetItem(cells[c]);
            if (c == 0) item->setData(Qt::UserRole, id);
            if (c == 1) item->setForeground(d.value(QStringLiteral("lvl")).toInt() == 0 ? QColor(61, 220, 132) : QColor(255, 179, 71));
            if (c == 6 && !status.isEmpty()) item->setForeground(QColor(255, 179, 71));
            if (!alive) item->setForeground(QColor(110, 110, 110));
            fleet_->setItem(r, c, item);
        }
        if (id == selected_) fleet_->selectRow(r);
    }
}

void MainWindow::sendCommand(const QString &cmd) {
    if (selected_ < 0) return;
    QJsonObject extra;
    if (cmd == QStringLiteral("investigate")) {
        extra.insert(QStringLiteral("x"), picked_.x());
        extra.insert(QStringLiteral("y"), picked_.y());
    }
    const int target = selected_;
    api_.command(cmd, target, extra, [this, cmd, target](int status, const QJsonObject &r) {
        cmdMsg_->setText(status == 200 ? tr("%1 sent to D%2").arg(cmd).arg(target)
                                       : tr("%1 refused (%2)").arg(cmd, r.value(QStringLiteral("role")).toString(QString::number(status))));
    });
}

void MainWindow::decideSelectedTask(bool approve) {
    QListWidgetItem *item = tasks_->currentItem();
    if (!item) return;
    const int id = item->data(Qt::UserRole).toInt();
    api_.decideTask(id, approve, [this, id, approve](int status, const QJsonObject &) {
        cmdMsg_->setText(status == 200 ? tr("Task #%1 %2").arg(id).arg(approve ? tr("approved") : tr("rejected"))
                                       : tr("Task #%1: refused (%2)").arg(id).arg(status));
    });
}

void MainWindow::updateControls() {
    const bool in = api_.loggedIn();
    const bool canCommand = in && (api_.role() == QStringLiteral("operator") || api_.role() == QStringLiteral("commander"));
    loginAct_->setEnabled(!in);
    logoutAct_->setEnabled(in);
    pauseAct_->setEnabled(canCommand);
    selLabel_->setText(selected_ >= 0 ? tr("Selected: D%1").arg(selected_) : tr("Select a drone on the map or in the table"));
    for (QPushButton *b : {rtbBtn_, resumeBtn_, lostBtn_}) b->setEnabled(canCommand && selected_ >= 0);
    investigateBtn_->setEnabled(canCommand && selected_ >= 0 && havePicked_);
    QListWidgetItem *t = tasks_->currentItem();
    const bool pending = t && t->data(Qt::UserRole + 1).toBool();
    approveBtn_->setEnabled(canCommand && pending);
    rejectBtn_->setEnabled(canCommand && pending);
    if (!in) statusLabel_->setText(backend_.running() ? tr("Backend running: log in") : tr("Not connected"));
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

void MainWindow::showTab(int index) {
    if (auto *tabs = qobject_cast<QTabWidget *>(centralWidget())) tabs->setCurrentIndex(index);
}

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
