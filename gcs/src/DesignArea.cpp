#include "DesignArea.h"

#include "AirfoilBench.h"
#include "BalanceBench.h"
#include "CadStudio.h"
#include "ElectronicsBench.h"
#include "FlightBench.h"

#include "Figures.h"
#include "LiquidGlass.h"
#include "Paths.h"
#include "Plate.h"
#include "Py.h"
#include "Theme.h"

#include <QApplication>
#include <QAbstractSpinBox>
#include <QComboBox>
#include <QDate>
#include <QDateEdit>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFormLayout>
#include <QGridLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QProcess>
#include <QProgressBar>
#include <QPushButton>
#include <QRegularExpression>
#include <QRegularExpressionValidator>
#include <QScrollArea>
#include <QSpinBox>
#include <QSplitter>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTableWidget>
#include <QTextBrowser>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <utility>

using namespace theme;

namespace {
QPushButton *cmdButton(const QString &text, const char *kind = "command") {
    auto *b = new QPushButton(text);
    b->setProperty("kind", kind);
    return b;
}
QTextBrowser *infoBox() {
    auto *t = new QTextBrowser;
    t->setFrameShape(QFrame::NoFrame);
    t->viewport()->setAutoFillBackground(false);
    t->setOpenLinks(false);
    t->setFont(ui(10.5));
    t->document()->setDefaultStyleSheet(QStringLiteral(
        "table { border-collapse: collapse; } td, th { padding: 3px 10px 3px 0; } th { color: %1; text-align: left; font-weight: normal; }"
        "h3 { color: %2; font-size: 10pt; font-weight: normal; margin: 14px 0 6px 0; } .ok { color: %3; } .bad { color: %4; } .warn { color: %5; } .dim { color: %1; }")
        .arg(kDim.name(), kDim.name(), kAcid.name(), kSignal.name(), kWarn.name()));
    return t;
}
QString f(double v, int prec = 2) { return QString::number(v, 'f', prec); }
QString esc(const QString &s) { return s.toHtmlEscaped(); }
QString tomlString(QString s) { return QLatin1Char('"') + s.replace(QLatin1Char('\\'), QStringLiteral("\\\\")).replace(QLatin1Char('"'), QStringLiteral("\\\"")) + QLatin1Char('"'); }
QColor kindColor(const QString &k) {
    if (k == QStringLiteral("flight")) return kAcid;
    if (k == QStringLiteral("incident") || k == QStringLiteral("retired")) return kSignal;
    if (k == QStringLiteral("repair") || k == QStringLiteral("parts")) return kWarn;
    if (k == QStringLiteral("built") || k == QStringLiteral("software")) return kBone;
    return kDim;
}
// Replace `key = ...` inside the [model] table only (other tables reuse names like `name`).
QString setModelField(QString text, const QString &key, const QString &value) {
    const int start = text.indexOf(QStringLiteral("[model]"));
    if (start < 0) return text;
    int end = text.indexOf(QRegularExpression(QStringLiteral("\\n\\[")), start + 7);
    if (end < 0) end = int(text.size());
    QString block = text.mid(start, end - start);
    const QRegularExpression re(QStringLiteral("^%1\\s*=.*$").arg(key), QRegularExpression::MultilineOption);
    if (block.contains(re)) block.replace(re, key + QStringLiteral(" = ") + value);
    else block += QLatin1Char('\n') + key + QStringLiteral(" = ") + value;
    return text.left(start) + block + text.mid(end);
}
const QStringList kTypes = {QStringLiteral("fixed_wing"), QStringLiteral("flying_wing"), QStringLiteral("quadplane")};
const QStringList kLogKinds = {QStringLiteral("flight"), QStringLiteral("built"), QStringLiteral("software"), QStringLiteral("repair"),
                               QStringLiteral("parts"), QStringLiteral("incident"), QStringLiteral("inspection"), QStringLiteral("note"),
                               QStringLiteral("retired")};
}  // namespace

DesignArea::DesignArea(QWidget *parent) : QWidget(parent) {
    // Three stages. AIRCRAFT is one workbench around one aircraft: synthesize it from a mission
    // (or pick one from the fleet), shape it in 3-D, then analyse and fly it; every step works on
    // the aircraft on the bench, edits included. FLEET is the record (models, units, history);
    // BUILD the parts you make. Each page keeps its old number (kModels..kFlight) for the
    // console and --design-tab.
    tabs_ = new LiquidTabWidget;
    const QStringList stageNames = {tr("AIRCRAFT"), tr("FLEET"), tr("BUILD")};
    for (const QString &name : stageNames) {
        auto *stage = new LiquidTabWidget;
        stage->setDocumentMode(true);
        stages_ << stage;
        tabs_->addTab(stage, name);
    }
    tabs_->setTabToolTip(0, tr("One aircraft from mission to flight test: synthesize, shape in 3-D, analyse, fly"));
    tabs_->setTabToolTip(1, tr("Models and their revisions, units with their logbooks, design history"));
    tabs_->setTabToolTip(2, tr("Balance, airfoil curves for CAD, the electronics harness"));
    pages_.resize(kPageCount);
    auto add = [this](int page, int stage, QWidget *w, const QString &title) { pages_[page] = {stage, stages_[stage]->addTab(w, title)}; };
    cad_ = new CadStudio;
    cad_->setFleetDir(fleetDir());
    cad_->setPickerVisible(false);  // the AIRCRAFT bar picks
    flight_ = new FlightBench;
    add(kSynth, 0, buildSynth(), tr("1 · SYNTHESIZE"));
    add(kCad, 0, cad_, tr("2 · SHAPE · 3D"));
    add(kAero, 0, buildAero(), tr("3 · AERODYNAMICS"));
    add(kFlight, 0, flight_, tr("4 · FLIGHT TEST"));
    stages_[0]->setTabToolTip(0, tr("Generate the best airframe for a mission, then open a result on the bench"));
    stages_[0]->setTabToolTip(1, tr("The whole aircraft in 3-D: edit any dimension, it re-meshes and re-analyses live"));
    stages_[0]->setTabToolTip(2, tr("Vortex lattice: lift, drag, stability, trim, stall and performance of the aircraft on the bench"));
    stages_[0]->setTabToolTip(3, tr("Six-degree-of-freedom simulation: envelope, dynamic modes, handling qualities, manoeuvres, turbulence"));
    stages_[0]->setCornerWidget(buildCraftBar(), Qt::TopRightCorner);
    add(kModels, 1, buildModels(), tr("MODELS"));
    add(kUnits, 1, buildUnits(), tr("UNITS · LOGBOOK"));
    add(kHistory, 1, buildHistory(), tr("HISTORY"));
    balance_ = new BalanceBench;
    add(kBalance, 2, balance_, tr("BALANCE"));
    airfoils_ = new AirfoilBench;
    add(kAirfoils, 2, airfoils_, tr("AIRFOILS"));
    electronics_ = new ElectronicsBench;
    add(kElectronics, 2, electronics_, tr("ELECTRONICS"));
    connect(cad_, &CadStudio::savedRevision, this, [this] { refresh(); });
    connect(cad_, &CadStudio::aircraftChanged, this, &DesignArea::aircraftChanged);
    connect(cad_, &CadStudio::balanceRequested, this, [this](const QString &toml, const QString &label) {
        balance_->openText(toml, label);
        showTab(kBalance);
    });
    connect(flight_, &FlightBench::finished, this, &DesignArea::flightFinished);
    // "Watch in 3D": the run replayed on the airframe it was flown with
    connect(flight_, &FlightBench::replayRequested, this, [this](const QJsonObject &run, const QString &title) {
        showTab(kCad);
        cad_->replayFlight(run, title);
    });
    connect(flight_, &FlightBench::runShown, this, [this] {
        if (!replayQueued_) return;
        replayQueued_ = false;
        replayLastFlight();
    });
    // entering a step brings it up to date with the aircraft on the bench
    connect(stages_[0], &QTabWidget::currentChanged, this, [this](int) {
        QWidget *w = stages_[0]->currentWidget();
        if (w == flight_ && flight_->hasAircraft() && flight_->stale() && !pendingFlight_) flight_->runCard();
        else if (w && w != cad_ && w != flight_ && w->isAncestorOf(aeroNumbers_) && aeroStale_) runAnalysis();
    });
    connect(electronics_, &ElectronicsBench::openCodeFile, this, &DesignArea::editFile);
    // "Watch in 3D CAD": the same action played on the airframe
    connect(electronics_, &ElectronicsBench::actionTriggered, this, [this](const QString &code, const QJsonObject &action) {
        showTab(kCad);
        cad_->playActionFor(code, action);
    });
    theme::sizeToCurrentPage(tabs_->findChild<QStackedWidget *>());
    for (QTabWidget *stage : stages_) theme::sizeToCurrentPage(stage->findChild<QStackedWidget *>());
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(tabs_);
    refresh();
}

QWidget *DesignArea::buildCraftBar() {
    auto *bar = new QWidget;
    auto *row = new QHBoxLayout(bar);
    row->setContentsMargins(8, 0, 4, 4);
    row->setSpacing(6);
    auto *label = new QLabel(tr("On the bench"));
    label->setObjectName(QStringLiteral("dim"));
    craftModel_ = new QComboBox;
    craftModel_->setMinimumWidth(90);
    craftModel_->setToolTip(tr("The aircraft every step works on; a synthesis result opened in 3-D shows as unsaved"));
    craftRev_ = new QComboBox;
    craftRev_->setMinimumWidth(80);
    craftState_ = new QLabel;
    craftState_->setObjectName(QStringLiteral("dim"));
    row->addWidget(label);
    row->addWidget(craftModel_);
    row->addWidget(craftRev_);
    row->addWidget(craftState_);
    connect(craftModel_, &QComboBox::activated, this, [this] { selectAircraft(craftModel_->currentText(), 0); });
    connect(craftRev_, &QComboBox::activated, this, [this] {
        if (!craftModel_->currentText().isEmpty()) selectAircraft(craftModel_->currentText(), craftRev_->currentData().toInt());
    });
    return bar;
}

void DesignArea::fillCraftRevisions(const QString &codename, int revision) {
    craftRev_->clear();
    if (codename.isEmpty()) {
        craftRev_->addItem(tr("unsaved"), 0);
        return;
    }
    for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray())
        if (v.toObject().value(QStringLiteral("codename")).toString() == codename)
            for (int r = v.toObject().value(QStringLiteral("latest")).toInt(); r >= 1; --r) craftRev_->addItem(tr("rev %1").arg(r), r);
    craftRev_->setCurrentIndex(std::max(0, craftRev_->findData(revision)));
}

bool DesignArea::selectAircraft(const QString &codename, int revision) {
    const QString code = codename.trimmed().toUpper();
    if (code.isEmpty()) return false;
    if (code == cad_->code() && (revision == 0 || revision == cad_->revision())) return false;  // already there: keep any edits
    cad_->open(code, revision);
    return true;
}

// The bench's aircraft changed (opened, edited and re-meshed, or a synthesis result): every
// step follows it.
void DesignArea::aircraftChanged() {
    // the mission FROM BENCH took belongs to that aircraft: another one on the bench drops it,
    // so its hidden fields (climb, load factor, pack, avionics) cannot ride along unseen
    if (!benchMission_.isEmpty() && benchIdentity() != benchMissionOf_) setBenchMission(QString(), QString());
    craftModel_->blockSignals(true);
    craftModel_->setCurrentIndex(craftModel_->findText(cad_->code()));
    craftModel_->blockSignals(false);
    fillCraftRevisions(cad_->code(), cad_->revision());
    craftState_->setText(cad_->edited() ? tr("edited, unsaved") : cad_->code().isEmpty() ? tr("synthesis, unsaved") : QString());
    flight_->setAircraft(cad_->currentToml(), cad_->displayName());
    aeroStale_ = true;
    QWidget *w = stages_[0]->currentWidget();
    if (tabs_->currentIndex() == 0 && w && w->isAncestorOf(aeroNumbers_)) runAnalysis();
    if (pendingFlight_) runPendingFlight();
    else if (tabs_->currentIndex() == 0 && w == flight_ && flight_->stale()) flight_->runCard();
}

bool DesignArea::replayLastFlight() {
    if (pendingFlight_ || flight_->flying()) return replayQueued_ = true;
    const QJsonObject run = flight_->lastRun();
    if (run.isEmpty()) return false;
    showTab(kCad);
    cad_->replayFlight(run, flight_->lastRunTitle());
    return true;
}

void DesignArea::flightTest(const QString &codename, const QString &maneuver, const QString &turbulence, int revision) {
    pendingFlightCode_ = codename.trimmed().toUpper();
    pendingManeuver_ = maneuver;
    pendingFlight_ = true;
    if (!turbulence.isEmpty()) flight_->setTurbulence(turbulence);
    if (!maneuver.isEmpty()) flight_->setManeuver(maneuver);
    showTab(kFlight);
    // a different aircraft (or revision) flies once it has arrived on the bench
    if (!selectAircraft(pendingFlightCode_, revision)) runPendingFlight();
}

void DesignArea::runPendingFlight() {
    if (!pendingFlight_ || !flight_->hasAircraft()) return;
    if (!pendingFlightCode_.isEmpty() && pendingFlightCode_ != cad_->code()) return;
    pendingFlight_ = false;
    if (pendingManeuver_.isEmpty()) flight_->runCard();
    else flight_->fly();
}

DesignArea::~DesignArea() {
    synthTick_.stop();
    if (synthProc_) {
        synthProc_->disconnect(this);
        synthProc_->kill();
        synthProc_->waitForFinished(1000);
    }
}

void DesignArea::showTab(int page) {
    if (page < 0 || page >= pages_.size()) return;
    tabs_->setCurrentIndex(pages_[page].stage);
    stages_[pages_[page].stage]->setCurrentIndex(pages_[page].index);
}

void DesignArea::openCad(const QString &codename, int revision) {
    showTab(kCad);
    cad_->open(codename.trimmed().toUpper(), revision);
}
void DesignArea::layoutGear(const QString &codename, const QString &kind, int revision) {
    showTab(kCad);
    cad_->layoutGearFor(codename.trimmed().toUpper(), kind, revision);
}
void DesignArea::configure(const QString &codename, const QStringList &args, int revision) {
    showTab(kCad);
    cad_->configureFor(codename.trimmed().toUpper(), args, revision);
}
void DesignArea::openAirfoil(const QString &path, double scale, const QString &outDir) {
    showTab(kAirfoils);
    if (!path.isEmpty()) airfoils_->openFile(path, scale, outDir);
}
void DesignArea::openBalance(const QString &codename) {
    showTab(kBalance);
    balance_->open(codename.trimmed().toUpper());
}
void DesignArea::openElectronics(const QString &codename) {
    showTab(kElectronics);
    electronics_->open(codename.trimmed().toUpper());
}
QString DesignArea::fleetDir() const { return paths::repoRoot() + QStringLiteral("/fleet"); }
int DesignArea::modelCount() const { return int(list_.value(QStringLiteral("models")).toArray().size()); }
int DesignArea::unitCount() const { return int(list_.value(QStringLiteral("units")).toArray().size()); }

void DesignArea::refresh() {
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("list")}, [this](const QJsonDocument &doc, const QString &err) {
        if (doc.isNull()) {
            modelHead_->setText(tr("Cannot read the fleet: %1").arg(err));
            return;
        }
        list_ = doc.object();
        const QString keepModel = models_->currentItem() ? models_->currentItem()->data(Qt::UserRole).toString() : QString();
        const QString keepUnit = units_->currentItem() ? units_->currentItem()->data(Qt::UserRole).toString() : QString();
        models_->clear();
        for (QComboBox *c : {aeroModel_, historyModel_}) c->blockSignals(true), c->clear();
        for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray()) {
            const QJsonObject m = v.toObject();
            const QString code = m.value(QStringLiteral("codename")).toString();
            auto *it = new QListWidgetItem(QStringLiteral("%1   %2\n      %3 · REV %4 · %5 KG").arg(code, m.value(QStringLiteral("name")).toString().toUpper(),
                                                                                                  m.value(QStringLiteral("type")).toString().toUpper().replace(QLatin1Char('_'), QLatin1Char('-')))
                                               .arg(m.value(QStringLiteral("latest")).toInt()).arg(f(m.value(QStringLiteral("mass_kg")).toDouble())));
            it->setData(Qt::UserRole, code);
            models_->addItem(it);
            aeroModel_->addItem(code);
            historyModel_->addItem(code);
        }
        for (QComboBox *c : {aeroModel_, historyModel_}) c->blockSignals(false);
        {
            QStringList codes;
            for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray()) codes << v.toObject().value(QStringLiteral("codename")).toString();
            cad_->setModels(codes);
            craftModel_->blockSignals(true);
            craftModel_->clear();
            craftModel_->addItems(codes);
            craftModel_->setCurrentIndex(craftModel_->findText(cad_->code()));
            craftModel_->blockSignals(false);
            fillCraftRevisions(cad_->code(), cad_->revision());
            // the bench is never empty: the first model until you pick another
            if (cad_->code().isEmpty() && cad_->label().isEmpty() && !codes.isEmpty() && !pendingFlight_) selectAircraft(codes.first());
            balance_->setModels(codes);
            electronics_->setModels(codes);
        }
        units_->clear();
        for (const QJsonValue &v : list_.value(QStringLiteral("units")).toArray()) {
            const QJsonObject u = v.toObject();
            auto *it = new QListWidgetItem(QStringLiteral("%1   %2 REV %3\n      NODE %4 · %5 · %6 H").arg(u.value(QStringLiteral("tail")).toString(), u.value(QStringLiteral("model")).toString())
                                               .arg(u.value(QStringLiteral("revision")).toInt()).arg(u.value(QStringLiteral("node_id")).toInt())
                                               .arg(u.value(QStringLiteral("status")).toString().toUpper(), f(u.value(QStringLiteral("flight_hours")).toDouble(), 1)));
            it->setData(Qt::UserRole, u.value(QStringLiteral("tail")).toString());
            units_->addItem(it);
        }
        auto select = [](QListWidget *l, const QString &key) {
            for (int i = 0; i < l->count(); ++i)
                if (l->item(i)->data(Qt::UserRole).toString() == key) return l->setCurrentRow(i);
            if (l->count()) l->setCurrentRow(0);
        };
        select(models_, keepModel);
        select(units_, keepUnit);
        if (units_->count() == 0) {
            unitHead_->setText(tr("No units yet: NEW UNIT registers a physical aircraft built to one of your models."));
            logbook_->setEntries({}, tr("NO LOGBOOK"));
        }
        aeroModel_->setCurrentText(keepModel.isEmpty() ? aeroModel_->itemText(0) : keepModel);
        fillAeroRevisions(aeroModel_->currentText());
        showHistory(historyModel_->currentText());
        emit fleetChanged(modelCount(), unitCount());
    });
}

// ================================================================ models
QWidget *DesignArea::buildModels() {
    models_ = new QListWidget;
    models_->setFont(ui(11));
    connect(models_, &QListWidget::currentRowChanged, this, [this]() {
        if (models_->currentItem()) showModel(models_->currentItem()->data(Qt::UserRole).toString());
    });
    auto *newModel = cmdButton(tr("NEW MODEL"));
    newModel->setToolTip(tr("Start a design from a template or one of your models"));
    auto *newRev = cmdButton(tr("NEW REVISION"));
    newRev->setToolTip(tr("Copy the latest revision to the next number and open it for editing"));
    auto *edit = cmdButton(tr("EDIT FILE"), "");
    connect(newModel, &QPushButton::clicked, this, &DesignArea::newModel);
    connect(newRev, &QPushButton::clicked, this, &DesignArea::newRevision);
    connect(edit, &QPushButton::clicked, this, [this]() {
        const QString path = shownModel_.value(QStringLiteral("path")).toString();
        if (!path.isEmpty()) emit editFile(path);
    });
    auto *left = new Plate(tr("Models"));
    left->body()->addWidget(models_, 1);
    auto *lb = new QGridLayout;
    lb->addWidget(newModel, 0, 0);
    lb->addWidget(newRev, 0, 1);
    lb->addWidget(edit, 1, 0, 1, 2);
    left->body()->addLayout(lb);
    left->setMinimumWidth(240);

    modelRev_ = new QComboBox;
    connect(modelRev_, &QComboBox::activated, this, [this]() {
        if (models_->currentItem()) showModel(models_->currentItem()->data(Qt::UserRole).toString(), modelRev_->currentData().toInt());
    });
    modelHead_ = new QLabel;
    modelHead_->setWordWrap(true);
    modelHead_->setFont(ui(11));
    planform_ = new PlanformView;
    planform_->setEmptyText(tr("Select a model to inspect planform"));
    modelInfo_ = infoBox();
    auto *analyse = cmdButton(tr("ANALYSE AERODYNAMICS"), "primary");
    connect(analyse, &QPushButton::clicked, this, [this]() {
        analyseModel(shownModel_.value(QStringLiteral("codename")).toString(), shownModel_.value(QStringLiteral("revision")).toInt());
    });
    auto *flyIt = cmdButton(tr("FLIGHT TEST"));
    flyIt->setToolTip(tr("Put this revision on the AIRCRAFT bench and run its 6-DOF flight-test card"));
    connect(flyIt, &QPushButton::clicked, this, [this]() {
        const QString code = shownModel_.value(QStringLiteral("codename")).toString();
        if (code.isEmpty()) return;
        flightTest(code, QString(), QString(), shownModel_.value(QStringLiteral("revision")).toInt());
    });
    auto *right = new Plate(tr("Model"));
    auto *top = new QHBoxLayout;
    top->addWidget(modelHead_, 1);
    top->addWidget(modelRev_);
    top->addWidget(analyse);
    top->addWidget(flyIt);
    right->body()->addLayout(top);
    auto *split = new QSplitter;
    split->addWidget(planform_);
    split->addWidget(modelInfo_);
    split->setSizes({520, 520});
    right->body()->addWidget(split, 1);

    auto *page = new QSplitter;
    page->addWidget(left);
    page->addWidget(right);
    page->setSizes({380, 1100});
    return page;
}

void DesignArea::showModel(const QString &codename, int revision) {
    QStringList args{QStringLiteral("show"), codename};
    if (revision > 0) args << QStringLiteral("--rev") << QString::number(revision);
    py::json(this, QStringLiteral("swarmnet.design"), args, [this, codename, revision](const QJsonDocument &doc, const QString &err) {
        if (doc.isNull()) {
            modelHead_->setText(err);
            return;
        }
        const QJsonObject m = shownModel_ = doc.object();
        int latest = 0;
        for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray())
            if (v.toObject().value(QStringLiteral("codename")).toString() == codename) latest = v.toObject().value(QStringLiteral("latest")).toInt();
        if (revision == 0 || modelRev_->count() != latest) {
            modelRev_->clear();
            for (int r = latest; r >= 1; --r) modelRev_->addItem(tr("REV %1").arg(r), r);
        }
        modelRev_->setCurrentIndex(modelRev_->findData(m.value(QStringLiteral("revision")).toInt()));
        modelHead_->setText(QStringLiteral("<span style='font-size:15pt;color:%1'>%2</span>&nbsp;&nbsp;<span style='color:%3'>%4 · %5 · AUTOPILOT %6</span><br><span style='color:%7'>%8</span>")
                                .arg(kBone.name(), esc(m.value(QStringLiteral("name")).toString().toUpper()), kAcid.name(), codename,
                                     m.value(QStringLiteral("type")).toString().toUpper().replace(QLatin1Char('_'), QLatin1Char('-')),
                                     m.value(QStringLiteral("autopilot")).toString().toUpper(), kDim.name(), esc(m.value(QStringLiteral("notes")).toString())));
        planform_->setModel(m.value(QStringLiteral("surfaces")).toArray(), m.value(QStringLiteral("cg_x")).toDouble());

        QString h;
        h += QStringLiteral("<h3>FINDINGS</h3>");
        const QJsonArray findings = m.value(QStringLiteral("findings")).toArray();
        if (findings.isEmpty()) h += QStringLiteral("<div class='ok'>■ no problems found</div>");
        for (const QJsonValue &fv : findings) {
            const QJsonObject fo = fv.toObject();
            const QString lvl = fo.value(QStringLiteral("level")).toString();
            h += QStringLiteral("<div class='%1'>%2 %3</div>").arg(lvl == QStringLiteral("error") ? QStringLiteral("bad") : lvl == QStringLiteral("warning") ? QStringLiteral("warn") : QStringLiteral("dim"),
                                                                 lvl == QStringLiteral("info") ? QStringLiteral("·") : QStringLiteral("■"), esc(fo.value(QStringLiteral("text")).toString()));
        }
        h += QStringLiteral("<h3>LIFTING SURFACES</h3><table><tr><th>NAME</th><th>ROLE</th><th>SPAN</th><th>AREA</th><th>AR</th><th>AIRFOIL</th></tr>");
        for (const QJsonValue &sv : m.value(QStringLiteral("surfaces")).toArray()) {
            const QJsonObject s = sv.toObject();
            h += QStringLiteral("<tr><td>%1</td><td class='dim'>%2</td><td>%3 m</td><td>%4 m²</td><td>%5</td><td>%6</td></tr>")
                     .arg(esc(s.value(QStringLiteral("name")).toString()), s.value(QStringLiteral("role")).toString(), f(s.value(QStringLiteral("span")).toDouble()),
                          f(s.value(QStringLiteral("area")).toDouble(), 3), f(s.value(QStringLiteral("aspect_ratio")).toDouble(), 1), s.value(QStringLiteral("airfoil")).toString());
        }
        h += QStringLiteral("</table><h3>MASS · %1 KG · CG %2 M AFT OF DATUM</h3><table><tr><th>ITEM</th><th>KG</th><th>X</th></tr>")
                 .arg(f(m.value(QStringLiteral("mass_kg")).toDouble()), f(m.value(QStringLiteral("cg_x")).toDouble(), 3));
        for (const QJsonValue &iv : m.value(QStringLiteral("mass_items")).toArray()) {
            const QJsonObject i = iv.toObject();
            h += QStringLiteral("<tr><td>%1</td><td>%2</td><td class='dim'>%3</td></tr>").arg(esc(i.value(QStringLiteral("name")).toString()), f(i.value(QStringLiteral("kg")).toDouble(), 3),
                                                                                          f(i.value(QStringLiteral("x")).toDouble(), 3));
        }
        h += QStringLiteral("</table><h3>HARDWARE</h3><table>");
        for (const QJsonValue &cv : m.value(QStringLiteral("components")).toArray()) {
            const QJsonObject c = cv.toObject();
            QStringList prov;
            for (const QJsonValue &p : c.value(QStringLiteral("provides")).toArray()) prov << p.toString();
            h += QStringLiteral("<tr><td>%1</td><td class='dim'>%2</td></tr>").arg(esc(c.value(QStringLiteral("name")).toString()), prov.join(QStringLiteral(", ")));
        }
        QStringList have;
        for (const QJsonValue &s : m.value(QStringLiteral("sensors")).toArray()) have << s.toString();
        h += QStringLiteral("</table><h3>SOFTWARE: ONBOARD CORE + EXTENSIONS</h3><div class='ok'>■ onboard core (backbone)</div>");
        const QJsonObject needs = m.value(QStringLiteral("extension_needs")).toObject();
        for (auto it = needs.begin(); it != needs.end(); ++it) {
            QStringList missing, all;
            for (const QJsonValue &n : it.value().toArray()) {
                all << n.toString();
                if (!have.contains(n.toString())) missing << n.toString();
            }
            h += QStringLiteral("<div class='%1'>■ %2 <span class='dim'>%3</span></div>")
                     .arg(missing.isEmpty() ? QStringLiteral("ok") : QStringLiteral("bad"), it.key(),
                          missing.isEmpty() ? (all.isEmpty() ? QString() : QStringLiteral("uses ") + all.join(QStringLiteral(", "))) : QStringLiteral("missing ") + missing.join(QStringLiteral(", ")));
        }
        modelInfo_->setHtml(h);
    });
}

void DesignArea::newModel() {
    QDialog dlg(this);
    dlg.setWindowTitle(tr("NEW MODEL"));
    auto *name = new QLineEdit;
    name->setPlaceholderText(tr("e.g. Kestrel"));
    auto *code = new QLineEdit;
    code->setPlaceholderText(tr("e.g. KST"));
    code->setValidator(new QRegularExpressionValidator(QRegularExpression(QStringLiteral("[A-Z][A-Z0-9]{1,7}")), code));
    auto *from = new QComboBox;
    for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray()) {
        const QJsonObject m = v.toObject();
        from->addItem(QStringLiteral("%1 · %2").arg(m.value(QStringLiteral("codename")).toString(), m.value(QStringLiteral("name")).toString()), m.value(QStringLiteral("codename")).toString());
    }
    auto *form = new QFormLayout(&dlg);
    form->addRow(tr("NAME"), name);
    form->addRow(tr("CODE NAME"), code);
    form->addRow(tr("START FROM"), from);
    form->addRow(new QLabel(tr("The copy is revision 1 of the new model; edit its geometry, masses and hardware next.")));
    auto *box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form->addRow(box);
    connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (dlg.exec() != QDialog::Accepted || name->text().trimmed().isEmpty() || code->text().size() < 2) return;
    const QString c = code->text();
    if (QDir(fleetDir() + QStringLiteral("/models/") + c).exists()) {
        QMessageBox::warning(this, tr("NEW MODEL"), tr("A model with code name %1 already exists.").arg(c));
        return;
    }
    const QString src = from->currentData().toString();
    QStringList revs = QDir(fleetDir() + QStringLiteral("/models/") + src).entryList({QStringLiteral("rev-*.toml")}, QDir::Files, QDir::Name);
    QFile in(fleetDir() + QStringLiteral("/models/") + src + QLatin1Char('/') + revs.value(revs.size() - 1));
    if (!in.open(QIODevice::ReadOnly)) return;
    QString text = QString::fromUtf8(in.readAll());
    // drop the source's leading comment block, put our own header
    QStringList lines = text.split(QLatin1Char('\n'));
    while (!lines.isEmpty() && lines.first().startsWith(QLatin1Char('#'))) lines.removeFirst();
    text = QStringLiteral("# %1 (%2). Axes: x aft from the datum, y right, z up; metres, kilograms.\n").arg(name->text().trimmed(), c) + lines.join(QLatin1Char('\n'));
    text = setModelField(text, QStringLiteral("name"), tomlString(name->text().trimmed()));
    text = setModelField(text, QStringLiteral("codename"), tomlString(c));
    text = setModelField(text, QStringLiteral("revision"), QStringLiteral("1"));
    text = setModelField(text, QStringLiteral("date"), tomlString(QDate::currentDate().toString(Qt::ISODate)));
    text = setModelField(text, QStringLiteral("notes"), tomlString(tr("Started from %1.").arg(src)));
    QDir().mkpath(fleetDir() + QStringLiteral("/models/") + c);
    const QString path = fleetDir() + QStringLiteral("/models/") + c + QStringLiteral("/rev-001.toml");
    QFile out(path);
    if (!out.open(QIODevice::WriteOnly)) return;
    out.write(text.toUtf8());
    out.close();
    refresh();
    emit editFile(path);
}

void DesignArea::newRevision() {
    const QString code = shownModel_.value(QStringLiteral("codename")).toString();
    if (code.isEmpty()) return;
    QStringList revs = QDir(fleetDir() + QStringLiteral("/models/") + code).entryList({QStringLiteral("rev-*.toml")}, QDir::Files, QDir::Name);
    if (revs.isEmpty()) return;
    const int next = revs.size() + 1;
    QFile in(fleetDir() + QStringLiteral("/models/") + code + QLatin1Char('/') + revs.last());
    if (!in.open(QIODevice::ReadOnly)) return;
    QString text = QString::fromUtf8(in.readAll());
    text = setModelField(text, QStringLiteral("revision"), QString::number(next));
    text = setModelField(text, QStringLiteral("date"), tomlString(QDate::currentDate().toString(Qt::ISODate)));
    text = setModelField(text, QStringLiteral("notes"), tomlString(tr("Describe what changed in this revision.")));
    const QString path = fleetDir() + QStringLiteral("/models/%1/rev-%2.toml").arg(code).arg(next, 3, 10, QLatin1Char('0'));
    QFile out(path);
    if (!out.open(QIODevice::WriteOnly)) return;
    out.write(text.toUtf8());
    out.close();
    refresh();
    emit editFile(path);
}

// ================================================================ units
QWidget *DesignArea::buildUnits() {
    units_ = new QListWidget;
    units_->setFont(ui(11));
    connect(units_, &QListWidget::currentRowChanged, this, [this]() {
        if (units_->currentItem()) showUnit(units_->currentItem()->data(Qt::UserRole).toString());
    });
    auto *newUnit = cmdButton(tr("NEW UNIT"));
    newUnit->setToolTip(tr("Register a physical aircraft built to a model revision"));
    auto *addLog = cmdButton(tr("ADD LOG ENTRY"));
    auto *edit = cmdButton(tr("EDIT FILE"), "");
    connect(newUnit, &QPushButton::clicked, this, &DesignArea::newUnit);
    connect(addLog, &QPushButton::clicked, this, &DesignArea::addLogEntry);
    connect(edit, &QPushButton::clicked, this, [this]() {
        if (units_->currentItem()) emit editFile(fleetDir() + QStringLiteral("/units/") + units_->currentItem()->data(Qt::UserRole).toString() + QStringLiteral(".toml"));
    });
    auto *left = new Plate(tr("Units"));
    left->body()->addWidget(units_, 1);
    auto *lb = new QGridLayout;
    lb->addWidget(newUnit, 0, 0);
    lb->addWidget(addLog, 0, 1);
    lb->addWidget(edit, 1, 0, 1, 2);
    left->body()->addLayout(lb);
    left->setMinimumWidth(240);
    unitHead_ = new QLabel;
    unitHead_->setWordWrap(true);
    unitHead_->setFont(ui(11));
    logbook_ = new TimelineView;
    auto *scroll = new QScrollArea;
    scroll->setWidget(logbook_);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto *right = new Plate(tr("Logbook"));
    right->body()->addWidget(unitHead_);
    right->body()->addWidget(scroll, 1);
    auto *page = new QSplitter;
    page->addWidget(left);
    page->addWidget(right);
    page->setSizes({380, 1100});
    return page;
}

QJsonObject DesignArea::unitJson(const QString &tail) const {
    for (const QJsonValue &v : list_.value(QStringLiteral("units")).toArray())
        if (v.toObject().value(QStringLiteral("tail")).toString() == tail) return v.toObject();
    return {};
}

void DesignArea::showUnit(const QString &tail) {
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("unit"), tail}, [this](const QJsonDocument &doc, const QString &err) {
        if (doc.isNull()) {
            unitHead_->setText(err);
            return;
        }
        const QJsonObject u = doc.object();
        unitHead_->setText(QStringLiteral("<span style='font-size:15pt;color:%1'>%2</span>&nbsp;&nbsp;<span style='color:%3'>%4 REV %5 · NODE %6 · %7 · %8 FLIGHT HOURS</span>%9")
                               .arg(kBone.name(), u.value(QStringLiteral("tail")).toString(), kAcid.name(), u.value(QStringLiteral("model")).toString())
                               .arg(u.value(QStringLiteral("revision")).toInt()).arg(u.value(QStringLiteral("node_id")).toInt())
                               .arg(u.value(QStringLiteral("status")).toString().toUpper(), f(u.value(QStringLiteral("flight_hours")).toDouble(), 1),
                                    u.value(QStringLiteral("name")).toString().isEmpty() ? QString() : QStringLiteral("<br><span style='color:%1'>%2</span>").arg(kDim.name(), esc(u.value(QStringLiteral("name")).toString()))));
        QList<TimelineView::Entry> entries;
        const QJsonArray log = u.value(QStringLiteral("log")).toArray();
        for (int i = int(log.size()) - 1; i >= 0; --i) {  // newest first
            const QJsonObject e = log[i].toObject();
            const QString kind = e.value(QStringLiteral("kind")).toString();
            QString title;
            if (e.value(QStringLiteral("hours")).toDouble() > 0) title = QStringLiteral("%1 H").arg(f(e.value(QStringLiteral("hours")).toDouble(), 2));
            if (!e.value(QStringLiteral("software")).toString().isEmpty()) title = QStringLiteral("V") + e.value(QStringLiteral("software")).toString();
            entries.append({e.value(QStringLiteral("date")).toString(), kind, title, {e.value(QStringLiteral("text")).toString()}, kindColor(kind)});
        }
        logbook_->setEntries(entries, tr("NO LOG ENTRIES YET"));
    });
}

void DesignArea::newUnit() {
    if (list_.value(QStringLiteral("models")).toArray().isEmpty()) return;
    QDialog dlg(this);
    dlg.setWindowTitle(tr("NEW UNIT"));
    auto *model = new QComboBox;
    for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray()) model->addItem(v.toObject().value(QStringLiteral("codename")).toString(), v.toObject().value(QStringLiteral("latest")).toInt());
    auto *rev = new QSpinBox;
    auto *tail = new QLineEdit;
    auto *node = new QSpinBox;
    node->setRange(1, 250);
    auto *name = new QLineEdit;
    name->setPlaceholderText(tr("optional nickname"));
    QSet<int> usedNodes;
    QSet<QString> usedTails;
    for (const QJsonValue &v : list_.value(QStringLiteral("units")).toArray()) {
        usedNodes.insert(v.toObject().value(QStringLiteral("node_id")).toInt());
        usedTails.insert(v.toObject().value(QStringLiteral("tail")).toString());
    }
    int n = 1;
    while (usedNodes.contains(n)) ++n;
    node->setValue(n);
    auto update = [&]() {
        rev->setRange(1, model->currentData().toInt());
        rev->setValue(model->currentData().toInt());
        int k = 1;
        while (usedTails.contains(QStringLiteral("%1-%2").arg(model->currentText()).arg(k, 2, 10, QLatin1Char('0')))) ++k;
        tail->setText(QStringLiteral("%1-%2").arg(model->currentText()).arg(k, 2, 10, QLatin1Char('0')));
    };
    connect(model, &QComboBox::currentIndexChanged, &dlg, update);
    update();
    auto *form = new QFormLayout(&dlg);
    form->addRow(tr("MODEL"), model);
    form->addRow(tr("BUILT TO REVISION"), rev);
    form->addRow(tr("TAIL NUMBER"), tail);
    form->addRow(tr("SWARM NODE ID"), node);
    form->addRow(tr("NAME"), name);
    auto *box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form->addRow(box);
    connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    if (dlg.exec() != QDialog::Accepted || tail->text().trimmed().isEmpty()) return;
    const QString path = fleetDir() + QStringLiteral("/units/") + tail->text().trimmed() + QStringLiteral(".toml");
    if (QFile::exists(path) || usedNodes.contains(node->value())) {
        QMessageBox::warning(this, tr("NEW UNIT"), tr("That tail number or node id is already in use."));
        return;
    }
    QFile out(path);
    if (!out.open(QIODevice::WriteOnly)) return;
    const QString today = QDate::currentDate().toString(Qt::ISODate);
    out.write(QStringLiteral("[unit]\ntail = %1\nname = %2\nmodel = %3\nrevision = %4\nnode_id = %5\nstatus = \"building\"\n\n[[log]]\ndate = %6\nkind = \"built\"\ntext = %7\n")
                  .arg(tomlString(tail->text().trimmed()), tomlString(name->text().trimmed()), tomlString(model->currentText()))
                  .arg(rev->value()).arg(node->value())
                  .arg(tomlString(today), tomlString(tr("Registered; build started to rev %1.").arg(rev->value())))
                  .toUtf8());
    out.close();
    refresh();
}

void DesignArea::addLogEntry() {
    if (!units_->currentItem()) return;
    const QString tail = units_->currentItem()->data(Qt::UserRole).toString();
    QDialog dlg(this);
    dlg.setWindowTitle(tr("LOG ENTRY · %1").arg(tail));
    auto *date = new QDateEdit(QDate::currentDate());
    date->setDisplayFormat(QStringLiteral("yyyy-MM-dd"));
    date->setCalendarPopup(true);
    auto *kind = new QComboBox;
    kind->addItems(kLogKinds);
    auto *text = new QLineEdit;
    auto *hours = new QDoubleSpinBox;
    hours->setRange(0, 100);
    hours->setDecimals(2);
    hours->setSuffix(tr(" h"));
    auto *sw = new QLineEdit;
    sw->setPlaceholderText(tr("e.g. 1.1.0 (software entries)"));
    auto *form = new QFormLayout(&dlg);
    form->addRow(tr("DATE"), date);
    form->addRow(tr("KIND"), kind);
    form->addRow(tr("WHAT HAPPENED"), text);
    form->addRow(tr("FLIGHT TIME"), hours);
    form->addRow(tr("SOFTWARE"), sw);
    auto *box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form->addRow(box);
    connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    dlg.resize(560, dlg.sizeHint().height());
    if (dlg.exec() != QDialog::Accepted || text->text().trimmed().isEmpty()) return;
    QFile file(fleetDir() + QStringLiteral("/units/") + tail + QStringLiteral(".toml"));
    if (!file.open(QIODevice::Append)) return;
    QString entry = QStringLiteral("\n[[log]]\ndate = %1\nkind = %2\ntext = %3\n").arg(tomlString(date->date().toString(Qt::ISODate)), tomlString(kind->currentText()), tomlString(text->text().trimmed()));
    if (hours->value() > 0) entry += QStringLiteral("hours = %1\n").arg(hours->value());
    if (!sw->text().trimmed().isEmpty()) entry += QStringLiteral("software = %1\n").arg(tomlString(sw->text().trimmed()));
    file.write(entry.toUtf8());
    file.close();
    refresh();
}

// ================================================================ aerodynamics
QWidget *DesignArea::buildAero() {
    aeroModel_ = new QComboBox;
    aeroRev_ = new QComboBox;
    connect(aeroModel_, &QComboBox::currentTextChanged, this, &DesignArea::fillAeroRevisions);
    aeroAlt_ = new QDoubleSpinBox;
    aeroAlt_->setRange(0, 5000);
    aeroAlt_->setDecimals(0);
    aeroAlt_->setSingleStep(250);
    aeroAlt_->setPrefix(tr("ALT "));
    aeroAlt_->setSuffix(tr(" M"));
    analyseBtn_ = cmdButton(tr("ANALYSE"), "primary");
    connect(analyseBtn_, &QPushButton::clicked, this, &DesignArea::runAnalysis);
    connect(aeroAlt_, &QDoubleSpinBox::editingFinished, this, &DesignArea::runAnalysis);
    aeroStatus_ = new QLabel(tr("The aircraft on the bench, edits included: vortex lattice over every lifting surface, then trim, stall, stability and performance."));
    aeroStatus_->setObjectName(QStringLiteral("dim"));
    aeroStatus_->setWordWrap(true);
    aeroPlan_ = new PlanformView;
    aeroPlan_->setEmptyText(tr("Run analysis to inspect lift distribution"));
    aeroNumbers_ = infoBox();
    powerChart_ = new ChartView;
    ldChart_ = new ChartView;
    liftChart_ = new ChartView;
    spanChart_ = new ChartView;
    powerChart_->setLabels(tr("Power needed vs speed"), tr("airspeed m/s"), tr("electrical W"));
    ldChart_->setLabels(tr("Lift / drag vs speed"), tr("airspeed m/s"), tr("L/D"));
    liftChart_->setLabels(tr("Lift and pitch vs angle"), tr("angle of attack deg"), tr("CL · Cm×10"));
    spanChart_->setLabels(tr("Wing loading along the span at trim"), tr("span station m"), tr("section cl"));

    auto *bar = new QHBoxLayout;
    aeroModel_->hide();  // the AIRCRAFT bar picks what is analysed
    aeroRev_->hide();
    bar->addWidget(aeroAlt_);
    bar->addWidget(analyseBtn_);
    bar->addWidget(aeroStatus_, 1);
    auto *left = new QSplitter(Qt::Vertical);
    left->addWidget(aeroPlan_);
    left->addWidget(aeroNumbers_);
    left->setSizes({330, 420});
    auto *charts = new QWidget;
    auto *cg = new QGridLayout(charts);
    cg->setContentsMargins(0, 0, 0, 0);
    cg->setSpacing(8);
    cg->addWidget(powerChart_, 0, 0);
    cg->addWidget(ldChart_, 0, 1);
    cg->addWidget(liftChart_, 1, 0);
    cg->addWidget(spanChart_, 1, 1);
    auto *split = new QSplitter;
    split->addWidget(left);
    split->addWidget(charts);
    split->setSizes({470, 1000});
    auto *plate = new Plate(tr("Aerodynamics"));
    plate->body()->addLayout(bar);
    plate->body()->addWidget(split, 1);
    return plate;
}

void DesignArea::fillAeroRevisions(const QString &codename) {
    aeroRev_->clear();
    for (const QJsonValue &v : list_.value(QStringLiteral("models")).toArray())
        if (v.toObject().value(QStringLiteral("codename")).toString() == codename)
            for (int r = v.toObject().value(QStringLiteral("latest")).toInt(); r >= 1; --r) aeroRev_->addItem(tr("REV %1").arg(r), r);
}

void DesignArea::analyseModel(const QString &codename, int revision) {
    showTab(kAero);
    const QString code = codename.trimmed().toUpper();
    if (code.isEmpty() || (code == cad_->code() && (revision == 0 || revision == cad_->revision()))) runAnalysis();
    else selectAircraft(code, revision);  // analysed when it arrives on the bench
}

void DesignArea::runAnalysis() {
    const QString toml = cad_->currentToml();
    if (toml.isEmpty()) {
        aeroStatus_->setText(tr("Put an aircraft on the bench first: pick one at the top right, or synthesize one."));
        return;
    }
    aeroStale_ = false;
    const QString name = cad_->displayName();
    analyseBtn_->setEnabled(false);
    aeroStatus_->setText(tr("Solving the vortex lattice for %1…").arg(name));
    const int req = ++aeroRequest_;
    const QStringList args{QStringLiteral("analyse"), QStringLiteral("--stdin"), QStringLiteral("--alt"), QString::number(aeroAlt_->value())};
    // surfaces for the drawing come from `show`; the report adds panels and loading
    py::jsonInput(this, QStringLiteral("swarmnet.design"), {QStringLiteral("show"), QStringLiteral("--stdin")}, toml.toUtf8(),
                  [this, args, toml, req](const QJsonDocument &shown, const QString &) {
        if (req != aeroRequest_) return;
        py::jsonInput(this, QStringLiteral("swarmnet.design"), args, toml.toUtf8(), [this, shown, req](const QJsonDocument &doc, const QString &err) {
            if (req != aeroRequest_) return;
            analyseBtn_->setEnabled(true);
            if (doc.isNull()) {
                aeroStatus_->setText(tr("Analysis failed: %1").arg(err));
                return;
            }
            const QJsonObject r = doc.object();
            const QJsonObject g = r.value(QStringLiteral("geometry")).toObject(), st = r.value(QStringLiteral("stability")).toObject();
            const QJsonObject tr_ = r.value(QStringLiteral("trim")).toObject(), sl = r.value(QStringLiteral("stall")).toObject();
            const QJsonObject p = r.value(QStringLiteral("performance")).toObject();
            aeroStatus_->setText(tr("%1 panels · %2").arg(g.value(QStringLiteral("panels")).toInt()).arg(r.value(QStringLiteral("model")).toObject().value(QStringLiteral("name")).toString()));
            aeroPlan_->setModel(shown.object().value(QStringLiteral("surfaces")).toArray(), g.value(QStringLiteral("cg_x")).toDouble());
            aeroPlan_->setReport(r);

            auto row = [](const QString &k, const QString &v, const QString &cls = QString()) {
                return QStringLiteral("<tr><th>%1</th><td class='%3'>%2</td></tr>").arg(k, v, cls);
            };
            const double sm = st.value(QStringLiteral("static_margin")).toDouble();
            QString h = QStringLiteral("<h3>VERDICT</h3>");
            const QJsonArray warnings = r.value(QStringLiteral("warnings")).toArray();
            if (warnings.isEmpty()) h += QStringLiteral("<div class='ok'>■ stable, trims, no warnings</div>");
            for (const QJsonValue &w : warnings) h += QStringLiteral("<div class='warn'>■ %1</div>").arg(esc(w.toString()));
            h += QStringLiteral("<h3>FLIGHT</h3><table>");
            h += row(tr("STALL"), QStringLiteral("%1 m/s · CLmax %2 · first at %3% of %4").arg(f(p.value(QStringLiteral("v_stall")).toDouble(), 1), f(sl.value(QStringLiteral("cl_max")).toDouble()),
                                                                                                QString::number(qRound(sl.value(QStringLiteral("station")).toDouble() * 100)), sl.value(QStringLiteral("surface")).toString()));
            h += row(tr("TRIM (HANDS OFF)"), tr_.value(QStringLiteral("v")).isNull() ? tr("none") : QStringLiteral("%1 m/s at %2°").arg(f(tr_.value(QStringLiteral("v")).toDouble(), 1), f(tr_.value(QStringLiteral("alpha_deg")).toDouble(), 1)),
                     tr_.value(QStringLiteral("v")).isNull() ? QStringLiteral("bad") : QString());
            h += row(tr("BEST GLIDE"), QStringLiteral("L/D %1 at %2 m/s · sink %3 m/s").arg(f(p.value(QStringLiteral("ld_max")).toDouble(), 1), f(p.value(QStringLiteral("v_best_glide")).toDouble(), 1), f(p.value(QStringLiteral("sink_mps")).toDouble())));
            h += row(tr("LOITER"), QStringLiteral("%1 W at %2 m/s").arg(f(p.value(QStringLiteral("p_cruise_w")).toDouble(), 0), f(p.value(QStringLiteral("v_loiter")).toDouble(), 1)));
            h += row(tr("ENDURANCE"), QStringLiteral("%1 min").arg(f(p.value(QStringLiteral("endurance_min")).toDouble(), 0)), QStringLiteral("ok"));
            h += row(tr("RANGE"), QStringLiteral("%1 km at %2 m/s").arg(f(p.value(QStringLiteral("range_km")).toDouble(), 1), f(p.value(QStringLiteral("v_best_range")).toDouble(), 1)));
            h += row(tr("TOP SPEED"), p.value(QStringLiteral("v_max_level")).isNull() ? tr("n/a") : QStringLiteral("%1 m/s").arg(f(p.value(QStringLiteral("v_max_level")).toDouble(), 1)));
            h += row(tr("CLIMB"), QStringLiteral("%1 m/s at %2 m/s").arg(f(p.value(QStringLiteral("climb_mps")).toDouble(), 1), f(p.value(QStringLiteral("v_climb")).toDouble(), 1)));
            for (const QJsonValue &tv : p.value(QStringLiteral("turns")).toArray()) {
                const QJsonObject t = tv.toObject();
                h += row(tr("TURN %1°").arg(t.value(QStringLiteral("bank_deg")).toInt()), QStringLiteral("radius %1 m at %2 m/s").arg(f(t.value(QStringLiteral("radius_m")).toDouble(), 0), f(t.value(QStringLiteral("v")).toDouble(), 1)));
            }
            h += row(tr("THRUST / WEIGHT"), f(p.value(QStringLiteral("thrust_to_weight")).toDouble()));
            const QJsonObject hover = r.value(QStringLiteral("hover")).toObject();
            if (!hover.isEmpty())
                h += row(tr("HOVER"), QStringLiteral("%1 W · %2 min on the battery").arg(f(hover.value(QStringLiteral("power_w")).toDouble(), 0), f(hover.value(QStringLiteral("endurance_min")).toDouble(), 1)));
            h += QStringLiteral("</table><h3>STABILITY</h3><table>");
            h += row(tr("STATIC MARGIN"), QStringLiteral("%1 % of MAC").arg(f(sm * 100, 1)), sm < 0 ? QStringLiteral("bad") : sm < 0.05 || sm > 0.3 ? QStringLiteral("warn") : QStringLiteral("ok"));
            h += row(tr("NEUTRAL POINT"), QStringLiteral("x = %1 m (CG %2 m)").arg(f(st.value(QStringLiteral("x_np")).toDouble(), 3), f(g.value(QStringLiteral("cg_x")).toDouble(), 3)));
            const QJsonArray cgr = st.value(QStringLiteral("cg_range")).toArray();
            if (cgr.size() == 2)
                h += row(tr("CG RANGE"), QStringLiteral("x = %1 to %2 m (%3-%4 % margin)%5")
                                             .arg(f(cgr[0].toDouble(), 3), f(cgr[1].toDouble(), 3))
                                             .arg(qRound(st.value(QStringLiteral("cg_range_margins")).toArray()[0].toDouble() * 100))
                                             .arg(qRound(st.value(QStringLiteral("cg_range_margins")).toArray()[1].toDouble() * 100))
                                             .arg(st.value(QStringLiteral("cm_alpha_fuselage")).toDouble() == 0 ? tr(" · no fuselage moment") : QString()));
            h += row(tr("LIFT SLOPE"), QStringLiteral("%1 /rad").arg(f(st.value(QStringLiteral("cl_alpha")).toDouble())));
            h += row(tr("Cm_α"), f(st.value(QStringLiteral("cm_alpha")).toDouble(), 3), st.value(QStringLiteral("cm_alpha")).toDouble() < 0 ? QStringLiteral("ok") : QStringLiteral("bad"));
            h += row(tr("Cn_β WEATHERCOCK"), f(st.value(QStringLiteral("cn_beta")).toDouble(), 3), st.value(QStringLiteral("cn_beta")).toDouble() > 0 ? QStringLiteral("ok") : QStringLiteral("bad"));
            h += row(tr("Cl_β DIHEDRAL EFFECT"), f(st.value(QStringLiteral("cl_beta")).toDouble(), 3), st.value(QStringLiteral("cl_beta")).toDouble() < 0 ? QStringLiteral("ok") : QStringLiteral("bad"));
            h += QStringLiteral("</table><h3>GEOMETRY</h3><table>");
            h += row(tr("WING"), QStringLiteral("%1 m² · span %2 m · AR %3 · MAC %4 m").arg(f(g.value(QStringLiteral("s_ref")).toDouble(), 3), f(g.value(QStringLiteral("b_ref")).toDouble()),
                                                                                       f(g.value(QStringLiteral("aspect_ratio")).toDouble(), 1), f(g.value(QStringLiteral("c_ref")).toDouble(), 3)));
            h += row(tr("MASS"), QStringLiteral("%1 kg · wing loading %2 kg/m²").arg(f(g.value(QStringLiteral("mass_kg")).toDouble()), f(g.value(QStringLiteral("wing_loading_kg_m2")).toDouble(), 1)));
            h += QStringLiteral("</table><p class='dim'>Linear aerodynamics: no post-stall, induced drag within about 5 %, constant propeller efficiency, still air.</p>");
            aeroNumbers_->setHtml(h);

            fillAeroCharts(r, powerChart_, ldChart_, liftChart_, spanChart_);
        });
    });
}

// ================================================================ history
QWidget *DesignArea::buildHistory() {
    historyModel_ = new QComboBox;
    connect(historyModel_, &QComboBox::currentTextChanged, this, &DesignArea::showHistory);
    history_ = new TimelineView;
    auto *scroll = new QScrollArea;
    scroll->setWidget(history_);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto *plate = new Plate(tr("Design history"));
    auto *bar = new QHBoxLayout;
    bar->addWidget(historyModel_);
    auto *hint = new QLabel(tr("Every revision, what changed, and what it did to the aircraft's performance."));
    hint->setObjectName(QStringLiteral("dim"));
    bar->addWidget(hint, 1);
    plate->body()->addLayout(bar);
    plate->body()->addWidget(scroll, 1);
    return plate;
}

void DesignArea::showHistory(const QString &codename) {
    if (codename.isEmpty()) return;
    const int request = ++historyRequest_;
    py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("history"), codename}, [this, codename, request](const QJsonDocument &doc, const QString &err) {
        if (request != historyRequest_) return;
        if (doc.isNull()) {
            history_->setEntries({}, err);
            return;
        }
        const QJsonArray revs = doc.array();
        auto entries = std::make_shared<QList<TimelineView::Entry>>();
        for (int i = int(revs.size()) - 1; i >= 0; --i) {
            const QJsonObject r = revs[i].toObject();
            QStringList lines{r.value(QStringLiteral("notes")).toString()};
            for (const QJsonValue &c : r.value(QStringLiteral("changes")).toArray()) lines << QStringLiteral("· ") + c.toString();
            entries->append({r.value(QStringLiteral("date")).toString(), tr("revision"), QStringLiteral("REV %1").arg(r.value(QStringLiteral("revision")).toInt()), lines,
                             i == revs.size() - 1 ? kAcid : kBone});
        }
        history_->setEntries(*entries, tr("NO REVISIONS"));
        // then the performance of each revision, and the change from the one before it
        auto perf = std::make_shared<QHash<int, QJsonObject>>();
        for (int i = 0; i < revs.size(); ++i) {
            const int rev = revs[i].toObject().value(QStringLiteral("revision")).toInt();
            py::json(this, QStringLiteral("swarmnet.design"), {QStringLiteral("analyse"), codename, QStringLiteral("--rev"), QString::number(rev)},
                     [this, rev, request, perf, entries, n = int(revs.size())](const QJsonDocument &d, const QString &) {
                         if (request != historyRequest_ || d.isNull()) return;
                         perf->insert(rev, d.object());
                         if (perf->size() != n) return;
                         for (TimelineView::Entry &e : *entries) {
                             const int r = e.title.mid(4).toInt();
                             const QJsonObject now = perf->value(r), before = perf->value(r - 1);
                             auto num = [](const QJsonObject &o, const char *group, const char *key) {
                                 return o.value(QLatin1String(group)).toObject().value(QLatin1String(key)).toDouble();
                             };
                             auto delta = [&](const QString &label, const char *g, const char *k, double scale, const QString &unit, int prec) {
                                 const double a = num(now, g, k) * scale;
                                 if (before.isEmpty()) return QStringLiteral("%1 %2%3").arg(label, QString::number(a, 'f', prec), unit);
                                 const double b = num(before, g, k) * scale;
                                 return QStringLiteral("%1 %2%4 (%3)").arg(label, QString::number(a, 'f', prec), (a >= b ? QStringLiteral("+") : QString()) + QString::number(a - b, 'f', prec), unit);
                             };
                             e.lines.insert(1, QStringLiteral("▸ ") + QStringList{delta(tr("endurance"), "performance", "endurance_min", 1, QStringLiteral(" min"), 0),
                                                                                  delta(tr("stall"), "performance", "v_stall", 1, QStringLiteral(" m/s"), 1),
                                                                                  delta(tr("margin"), "stability", "static_margin", 100, QStringLiteral("%"), 1),
                                                                                  delta(tr("L/D"), "performance", "ld_max", 1, QString(), 1)}
                                                                          .join(QStringLiteral("   ")));
                         }
                         history_->setEntries(*entries, tr("NO REVISIONS"));
                     });
        }
    });
}


// ================================================================ synthesize
QWidget *DesignArea::buildSynth() {
    auto dimLabel = [](const QString &text) {
        auto *l = new QLabel(text);
        l->setObjectName(QStringLiteral("dim"));
        l->setFont(ui(9.5));
        return l;
    };
    auto spin = [](double lo, double hi, double val, double step, int dec, const QString &suffix,
                   const QString &zeroText = QString()) {
        auto *s = new QDoubleSpinBox;
        s->setRange(lo, hi);
        s->setSingleStep(step);
        s->setDecimals(dec);
        s->setValue(val);
        if (!suffix.isEmpty()) s->setSuffix(suffix);
        if (!zeroText.isEmpty()) s->setSpecialValueText(zeroText);
        return s;
    };

    synthFamily_ = new QComboBox;
    synthFamily_->addItem(tr("ALL FAMILIES"), QStringLiteral("all"));
    synthFamily_->addItem(tr("CONVENTIONAL"), QStringLiteral("conventional"));
    synthFamily_->addItem(tr("TWIN BOOM"), QStringLiteral("twin_boom"));
    synthFamily_->addItem(tr("CANARD"), QStringLiteral("canard"));
    synthFamily_->addItem(tr("FLYING WING"), QStringLiteral("flying_wing"));
    synthFamily_->addItem(tr("DELTA"), QStringLiteral("delta"));

    synthObjective_ = new QComboBox;
    synthObjective_->addItem(tr("MIN MASS"), QStringLiteral("min_mass"));
    synthObjective_->addItem(tr("MIN POWER"), QStringLiteral("min_power"));
    synthObjective_->addItem(tr("MAX ENDURANCE"), QStringLiteral("max_endurance"));

    synthMaterial_ = new QComboBox;
    synthMaterial_->addItem(tr("PRINTED"), QStringLiteral("printed"));
    synthMaterial_->addItem(tr("FOAM"), QStringLiteral("foam"));
    synthMaterial_->addItem(tr("COMPOSITE"), QStringLiteral("composite"));

    synthPayload_ = spin(0.0, 25.0, 0.30, 0.10, 2, tr(" kg"), tr("none"));
    synthEndurance_ = spin(0.0, 600.0, 60.0, 10.0, 0, tr(" min"), tr("off"));
    synthRange_ = spin(0.0, 500.0, 0.0, 5.0, 0, tr(" km"), tr("off"));
    synthStall_ = spin(4.0, 35.0, 11.0, 0.5, 1, tr(" m/s"));
    synthCruise_ = spin(0.0, 80.0, 0.0, 1.0, 1, tr(" m/s"), tr("auto"));
    synthMinSpan_ = spin(0.30, 10.0, 0.50, 0.10, 2, tr(" m"));
    synthMaxSpan_ = spin(0.50, 15.0, 2.00, 0.10, 2, tr(" m"));
    synthMaxMass_ = spin(0.0, 50.0, 0.0, 0.25, 2, tr(" kg"), tr("none"));
    synthAlt_ = spin(0.0, 5000.0, 0.0, 250.0, 0, tr(" m"));

    synthStarts_ = new QSpinBox;
    synthStarts_->setRange(1, 8);
    synthStarts_->setValue(2);
    synthStarts_->setSuffix(tr(" starts"));
    synthStarts_->setButtonSymbols(QAbstractSpinBox::NoButtons);
    synthStarts_->setToolTip(tr("Multistart SQP solves per airfoil (1 = quick preview, 2 = default, 3+ = thorough)"));

    auto *formWrap = new QWidget;
    auto *form = new QGridLayout(formWrap);
    form->setContentsMargins(0, 2, 4, 2);
    form->setHorizontalSpacing(10);
    form->setVerticalSpacing(7);
    form->setColumnStretch(1, 1);
    int frow = 0;
    auto addField = [&](const QString &label, QWidget *w) {
        auto *lbl = dimLabel(label);
        lbl->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        form->addWidget(lbl, frow, 0, Qt::AlignLeft | Qt::AlignVCenter);
        form->addWidget(w, frow, 1);
        ++frow;
    };
    auto addPair = [&](const QString &label, QWidget *a, QWidget *b) {
        auto *lbl = dimLabel(label);
        lbl->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        auto *pair = new QWidget;
        auto *pl = new QHBoxLayout(pair);
        pl->setContentsMargins(0, 0, 0, 0);
        pl->setSpacing(6);
        pl->addWidget(a, 1);
        pl->addWidget(b, 1);
        form->addWidget(lbl, frow, 0, Qt::AlignLeft | Qt::AlignVCenter);
        form->addWidget(pair, frow, 1);
        ++frow;
    };
    addField(tr("FAMILY"), synthFamily_);
    addField(tr("OBJECTIVE"), synthObjective_);
    addField(tr("MATERIAL"), synthMaterial_);
    addPair(tr("PAYLOAD · MAX"), synthPayload_, synthMaxMass_);
    addPair(tr("ENDUR · RANGE"), synthEndurance_, synthRange_);
    addPair(tr("STALL · CRUISE"), synthStall_, synthCruise_);
    addPair(tr("SPAN MIN · MAX"), synthMinSpan_, synthMaxSpan_);
    addPair(tr("ALT · STARTS"), synthAlt_, synthStarts_);
    form->setRowStretch(frow, 1);

    auto *formScroll = new QScrollArea;
    formScroll->setWidget(formWrap);
    formScroll->setWidgetResizable(true);
    formScroll->setFrameShape(QFrame::NoFrame);

    synthRunBtn_ = cmdButton(tr("SYNTHESIZE"), "primary");
    synthRunBtn_->setToolTip(tr("Solve the constrained aerodynamic & mass optimization problem"));
    synthStopBtn_ = cmdButton(tr("STOP"), "danger");
    synthStopBtn_->setEnabled(false);
    connect(synthRunBtn_, &QPushButton::clicked, this, &DesignArea::runSynth);
    synthBenchBtn_ = cmdButton(tr("FROM BENCH"), "secondary");
    setBenchMission(QString(), QString());  // its tooltip
    connect(synthBenchBtn_, &QPushButton::clicked, this, &DesignArea::synthFromBench);
    connect(synthStopBtn_, &QPushButton::clicked, this, &DesignArea::stopSynth);
    synthTick_.setInterval(1000);
    connect(&synthTick_, &QTimer::timeout, this, &DesignArea::updateSynthElapsed);

    synthProgress_ = new QProgressBar;
    synthProgress_->setRange(0, 100);
    synthProgress_->setValue(0);
    synthProgress_->setTextVisible(false);
    synthProgress_->setFixedHeight(7);
    synthProgress_->setVisible(false);

    synthMeta_ = new QLabel;
    synthMeta_->setObjectName(QStringLiteral("dim"));
    synthMeta_->setFont(ui(9.0));
    synthMeta_->setVisible(false);

    synthStatus_ = new QLabel(tr("State a mission and press SYNTHESIZE: VLM aerodynamics, spar & propulsion mass buildup, SQP optimality certificate, and fine-mesh verification."));
    synthStatus_->setObjectName(QStringLiteral("dim"));
    synthStatus_->setWordWrap(true);

    auto *left = new Plate(tr("Mission"));
    left->setMinimumWidth(295);
    left->body()->addWidget(formScroll, 1);
    auto *btns = new QHBoxLayout;
    btns->setSpacing(8);
    btns->addWidget(synthBenchBtn_, 2);
    btns->addWidget(synthRunBtn_, 2);
    btns->addWidget(synthStopBtn_, 1);
    left->body()->addLayout(btns);
    left->body()->addWidget(synthProgress_);
    left->body()->addWidget(synthMeta_);
    left->body()->addWidget(synthStatus_);

    // right: ranking table + selected planform + certificate / multipliers / verification / dynamics
    synthHead_ = new QLabel(tr("<span style='color:%1'>Run synthesis to compare optimal airframes across families.</span>").arg(kDim.name()));
    synthHead_->setWordWrap(true);
    synthHead_->setFont(ui(11));

    synthCode_ = new QLineEdit;
    synthCode_->setPlaceholderText(tr("CODE"));
    synthCode_->setValidator(new QRegularExpressionValidator(QRegularExpression(QStringLiteral("[A-Z][A-Z0-9]{1,7}")), synthCode_));
    synthCode_->setFixedWidth(92);
    synthCode_->setToolTip(tr("Fleet model code name (2-8 uppercase letters/digits), e.g. FWS or KST"));

    synthWriteBtn_ = cmdButton(tr("WRITE AS"), "command");
    synthWriteBtn_->setEnabled(false);
    synthWriteBtn_->setToolTip(tr("Save the selected optimal design as the next revision in fleet/models/<CODE>"));
    connect(synthWriteBtn_, &QPushButton::clicked, this, &DesignArea::writeSynthesized);
    connect(synthCode_, &QLineEdit::textChanged, this, [this]() {
        const int row = synthRank_->currentRow();
        const bool feasible = row >= 0 && row < synthRanking_.size() && synthRanking_[row].toObject().value(QStringLiteral("ok")).toBool();
        synthWriteBtn_->setEnabled(feasible && synthCode_->text().size() >= 2);
    });

    synthAeroBtn_ = cmdButton(tr("OPEN IN AERO"), "primary");
    synthAeroBtn_->setEnabled(false);
    synthAeroBtn_->setToolTip(tr("Analyse the saved model in the Aerodynamics tab"));
    connect(synthAeroBtn_, &QPushButton::clicked, this, [this]() {
        if (!synthWrittenCode_.isEmpty()) analyseModel(synthWrittenCode_, synthWrittenRev_);
    });

    synthCadBtn_ = cmdButton(tr("OPEN IN 3D"), "primary");
    synthCadBtn_->setEnabled(false);
    synthCadBtn_->setToolTip(tr("See the selected result as a full 3-D model, edit it live and save it"));
    connect(synthCadBtn_, &QPushButton::clicked, this, [this]() {
        const int row = synthRank_->currentRow();
        if (row < 0 || row >= synthRanking_.size()) return;
        const QJsonObject item = synthRanking_[row].toObject();
        const QString toml = item.value(QStringLiteral("model_toml")).toString();
        if (toml.isEmpty()) return;
        showTab(kCad);
        cad_->openText(toml, tr("synthesis #%1 (%2)").arg(row + 1).arg(item.value(QStringLiteral("family")).toString()));
    });

    synthRank_ = new QTableWidget(0, 7);
    synthRank_->setHorizontalHeaderLabels({tr("#"), tr("FAMILY"), tr("AIRFOIL"), tr("MASS"), tr("ENDURANCE"), tr("CERTIFICATE"), tr("VLM CHECK")});
    synthRank_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    synthRank_->setSelectionBehavior(QAbstractItemView::SelectRows);
    synthRank_->setSelectionMode(QAbstractItemView::SingleSelection);
    synthRank_->setAlternatingRowColors(true);
    synthRank_->setShowGrid(false);
    synthRank_->setWordWrap(false);
    synthRank_->verticalHeader()->hide();
    synthRank_->horizontalHeader()->setMinimumSectionSize(38);
    synthRank_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    synthRank_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    synthRank_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    synthRank_->horizontalHeader()->setSectionResizeMode(3, QHeaderView::Fixed);
    synthRank_->horizontalHeader()->setSectionResizeMode(4, QHeaderView::Fixed);
    synthRank_->horizontalHeader()->setSectionResizeMode(5, QHeaderView::Stretch);
    synthRank_->horizontalHeader()->setSectionResizeMode(6, QHeaderView::ResizeToContents);
    synthRank_->setColumnWidth(3, 88);
    synthRank_->setColumnWidth(4, 98);
    synthRank_->setMinimumHeight(110);
    connect(synthRank_, &QTableWidget::itemSelectionChanged, this, [this]() {
        const int row = synthRank_->currentRow();
        if (row >= 0 && row < synthRanking_.size()) showSynthDetail(row);
        synthCadBtn_->setEnabled(row >= 0 && row < synthRanking_.size() && !synthRanking_[row].toObject().value(QStringLiteral("model_toml")).toString().isEmpty());
    });

    synthPlan_ = new PlanformView;
    synthPlan_->setEmptyText(tr("Planform of the selected design"));
    synthInfo_ = infoBox();
    synthInfo_->setHtml(QStringLiteral("<div class='dim' style='padding:36px 20px;text-align:center'>%1</div>")
                            .arg(tr("Certificate, binding constraints, fine-mesh checks and 6-DoF modes appear here.")));

    auto *detailSplit = new QSplitter;
    detailSplit->addWidget(synthPlan_);
    detailSplit->addWidget(synthInfo_);
    detailSplit->setSizes({460, 640});

    auto *rightSplit = new QSplitter(Qt::Vertical);
    rightSplit->addWidget(synthRank_);
    rightSplit->addWidget(detailSplit);
    rightSplit->setSizes({170, 560});

    synthPlate_ = new Plate(tr("Synthesised designs"));
    auto *top = new QHBoxLayout;
    top->setSpacing(8);
    top->addWidget(synthHead_, 1);
    top->addWidget(synthCode_);
    top->addWidget(synthWriteBtn_);
    top->addWidget(synthAeroBtn_);
    top->addWidget(synthCadBtn_);
    synthPlate_->body()->addLayout(top);
    synthPlate_->body()->addWidget(rightSplit, 1);

    auto *page = new QSplitter;
    page->addWidget(left);
    page->addWidget(synthPlate_);
    page->setSizes({340, 1140});
    return page;
}

void DesignArea::synthFromBench() {
    const QString toml = cad_->currentToml();
    if (toml.isEmpty()) {
        synthStatus_->setText(tr("Put an aircraft on the bench first: pick one at the top right."));
        return;
    }
    const QString name = cad_->displayName();
    synthBenchBtn_->setEnabled(false);
    synthStatus_->setText(tr("Reading the mission of %1…").arg(name));
    readBenchMission(QString(), toml, name, false, false);
}

QString DesignArea::benchIdentity() const {
    return cad_->code().isEmpty() ? cad_->displayName().remove(tr(" · edited"))
                                  : QStringLiteral("%1 rev %2").arg(cad_->code()).arg(cad_->revision());
}

void DesignArea::setBenchMission(const QString &toml, const QString &of) {
    benchMission_ = toml;
    benchMissionOf_ = toml.isEmpty() ? QString() : of;
    const bool on = !benchMission_.isEmpty();
    synthBenchBtn_->setText(on ? tr("FROM BENCH ✓") : tr("FROM BENCH"));
    synthBenchBtn_->setToolTip(
        on ? tr("SYNTHESIZE carries the mission of %1: the form's figures, and its climb, load factor, pack and "
                "avionics. Another aircraft on the bench drops it; click to take it again.")
                 .arg(benchMissionOf_)
           : tr("Take the mission of the aircraft on the bench (its own, or what it flies today) and the family it is "
                "laid out like: synthesis then redesigns it for the same job"));
}

void DesignArea::readBenchMission(const QString &code, const QString &toml, const QString &name, bool fromDesign,
                                  bool quiet, std::function<void()> then) {
    {
        QStringList args{QStringLiteral("mission")};
        args << (code.isEmpty() ? QStringLiteral("--stdin") : code) << QStringLiteral("--json");
        if (fromDesign) args << QStringLiteral("--from-design");
        py::jsonInput(this, QStringLiteral("swarmnet.design"), args, toml.toUtf8(),
                      [this, code, toml, name, fromDesign, quiet, then](const QJsonDocument &doc, const QString &err) {
                          const QJsonObject d = doc.object();
                          const QJsonObject m = d.value(QStringLiteral("mission")).toObject();
                          if (m.isEmpty() && !fromDesign && err.isEmpty()) {
                              readBenchMission(code, toml, name, true, quiet, then);  // no [mission]: what it flies today
                              return;
                          }
                          if (!quiet) synthBenchBtn_->setEnabled(true);
                          if (m.isEmpty()) {
                              if (!quiet) synthStatus_->setText(err.isEmpty() ? tr("%1 has no mission to take.").arg(name) : err);
                              if (then) then();
                              return;
                          }
                          // the fields the form has no place for (climb, load factor, pack Wh/kg,
                          // avionics) travel as --mission: the revision text carries its [mission]
                          if (!quiet)
                              setBenchMission(fromDesign ? d.value(QStringLiteral("toml")).toString() : toml, benchIdentity());
                          auto v = [&](const char *k) { return m.value(QLatin1String(k)).toDouble(); };
                          auto combo = [](QComboBox *c, const QString &val) {
                              const int i = c->findData(val);
                              if (i >= 0) c->setCurrentIndex(i);
                          };
                          combo(synthFamily_, d.value(QStringLiteral("family")).toString());
                          combo(synthObjective_, m.value(QStringLiteral("objective")).toString());
                          combo(synthMaterial_, m.value(QStringLiteral("material")).toString());
                          synthPayload_->setValue(qMax(v("payload_kg"), synthPayload_->minimum()));
                          synthEndurance_->setValue(v("endurance_min"));
                          synthRange_->setValue(v("range_km"));
                          synthStall_->setValue(v("v_stall_max_mps"));
                          synthCruise_->setValue(v("v_cruise_mps"));
                          synthMinSpan_->setValue(v("min_span_m"));
                          synthMaxSpan_->setValue(v("max_span_m"));
                          synthMaxMass_->setValue(v("max_mass_kg"));
                          synthAlt_->setValue(v("alt_m"));
                          if (then) then();  // e.g. the flags after --like, which win over the model's mission
                          if (quiet) return;
                          synthStatus_->setText(
                              (fromDesign ? tr("%1 has no mission: the form holds it to what it flies today. ")
                                          : tr("The mission of %1. "))
                                  .arg(name) +
                              tr("Family %1, the layout it has; ALL FAMILIES compares the others. SYNTHESIZE redesigns it "
                                 "for the same job (climb %2 m/s, %3 g).")
                                  .arg(synthFamily_->currentText())
                                  .arg(v("climb_mps"), 0, 'f', 1)
                                  .arg(v("load_factor"), 0, 'g', 3));
                      });
    }
}

void DesignArea::runSynth() {
    if (synthProc_) return;
    if (synthEndurance_->value() <= 0.0 && synthRange_->value() <= 0.0) {
        synthStatus_->setText(tr("Set either ENDURANCE or RANGE above zero."));
        return;
    }
    if (synthMinSpan_->value() >= synthMaxSpan_->value()) {
        synthStatus_->setText(tr("MIN SPAN must be smaller than MAX SPAN."));
        return;
    }
    if (synthObjective_->currentData().toString() == QStringLiteral("max_endurance") && synthMaxMass_->value() <= 0.0) {
        synthStatus_->setText(tr("MAX ENDURANCE requires a MAX MASS cap (otherwise a larger battery always wins)."));
        return;
    }

    QStringList args{
        QStringLiteral("-m"),
        QStringLiteral("swarmnet.design"),
        QStringLiteral("synth"),
        QStringLiteral("--json"),
        QStringLiteral("--progress"),
        QStringLiteral("--family"),
        synthFamily_->currentData().toString(),
        QStringLiteral("--objective"),
        synthObjective_->currentData().toString(),
        QStringLiteral("--material"),
        synthMaterial_->currentData().toString(),
        QStringLiteral("--payload"),
        QString::number(synthPayload_->value(), 'f', 3),
        QStringLiteral("--endurance"),
        QString::number(synthEndurance_->value(), 'f', 1),
        QStringLiteral("--range"),
        QString::number(synthRange_->value(), 'f', 1),
        QStringLiteral("--stall"),
        QString::number(synthStall_->value(), 'f', 2),
        QStringLiteral("--cruise"),
        QString::number(synthCruise_->value(), 'f', 2),
        QStringLiteral("--min-span"),
        QString::number(synthMinSpan_->value(), 'f', 3),
        QStringLiteral("--max-span"),
        QString::number(synthMaxSpan_->value(), 'f', 3),
        QStringLiteral("--max-mass"),
        QString::number(synthMaxMass_->value(), 'f', 3),
        QStringLiteral("--alt"),
        QString::number(synthAlt_->value(), 'f', 0),
        QStringLiteral("--starts"),
        QString::number(synthStarts_->value()),
    };
    if (!benchMission_.isEmpty()) {
        // the bench aircraft's mission under the form's figures (the flags override it)
        QFile f(QDir::temp().filePath(QStringLiteral("swarmnet-synth-mission-%1.toml").arg(QApplication::applicationPid())));
        if (f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            f.write(benchMission_.toUtf8());
            f.close();
            args << QStringLiteral("--mission") << f.fileName();
        }
    }
    startSynthProcess(args, synthFamily_->currentText().toLower());
}

void DesignArea::syncSynthForm(const QStringList &extra) {
    auto setCombo = [](QComboBox *c, const QString &val) {
        const int idx = c->findData(val);
        if (idx >= 0) c->setCurrentIndex(idx);
    };
    for (qsizetype i = 0; i < extra.size(); ++i) {
        const QString &tok = extra[i];
        auto nextVal = [&]() -> QString { return (i + 1 < extra.size()) ? extra[++i] : QString(); };
        if (tok == QStringLiteral("--family")) setCombo(synthFamily_, nextVal());
        else if (tok == QStringLiteral("--objective")) setCombo(synthObjective_, nextVal());
        else if (tok == QStringLiteral("--material")) setCombo(synthMaterial_, nextVal());
        else if (tok == QStringLiteral("--payload")) synthPayload_->setValue(nextVal().toDouble());
        else if (tok == QStringLiteral("--endurance")) synthEndurance_->setValue(nextVal().toDouble());
        else if (tok == QStringLiteral("--range")) synthRange_->setValue(nextVal().toDouble());
        else if (tok == QStringLiteral("--stall")) synthStall_->setValue(nextVal().toDouble());
        else if (tok == QStringLiteral("--cruise")) synthCruise_->setValue(nextVal().toDouble());
        else if (tok == QStringLiteral("--min-span")) synthMinSpan_->setValue(nextVal().toDouble());
        else if (tok == QStringLiteral("--max-span")) synthMaxSpan_->setValue(nextVal().toDouble());
        else if (tok == QStringLiteral("--max-mass")) synthMaxMass_->setValue(nextVal().toDouble());
        else if (tok == QStringLiteral("--alt")) synthAlt_->setValue(nextVal().toDouble());
        else if (tok == QStringLiteral("--starts")) synthStarts_->setValue(nextVal().toInt());
    }
}

void DesignArea::runSynthArgs(const QString &cliArgs) {
    if (synthProc_) stopSynth();
    const QStringList extra = QProcess::splitCommand(cliArgs);

    // Sync the Mission form to the arguments so the UI matches the run. With --like the form
    // first takes that model's mission (an answer that comes later), then the flags, which win
    // in the run too, go over it.
    syncSynthForm(extra);
    const qsizetype like = extra.indexOf(QStringLiteral("--like"));
    if (like >= 0 && like + 1 < extra.size()) {
        const QString code = extra[like + 1].toUpper();
        readBenchMission(code, QString(), code, false, true, [this, extra] { syncSynthForm(extra); });
    }
    setBenchMission(QString(), QString());  // a run from arguments states its own mission

    QStringList args{QStringLiteral("-m"), QStringLiteral("swarmnet.design"), QStringLiteral("synth")};
    if (!extra.contains(QStringLiteral("--json"))) args << QStringLiteral("--json");
    if (!extra.contains(QStringLiteral("--progress"))) args << QStringLiteral("--progress");
    args << extra;
    // with --like and no --family the run takes that model's family, which the form learns later
    const QString label = like >= 0 && like + 1 < extra.size() && !extra.contains(QStringLiteral("--family"))
                              ? tr("the family of %1").arg(extra[like + 1].toUpper())
                              : synthFamily_->currentText().toLower();
    startSynthProcess(args, label);
}

void DesignArea::updateSynthElapsed() {
    if (!synthClock_.isValid()) return;
    const qint64 secs = synthClock_.elapsed() / 1000;
    const QString clockStr = QStringLiteral("%1:%2").arg(secs / 60, 2, 10, QLatin1Char('0')).arg(secs % 60, 2, 10, QLatin1Char('0'));
    if (synthFamiliesTotal_ > 0) {
        synthMeta_->setText(tr("Elapsed %1 · families done %2/%3").arg(clockStr).arg(synthFamiliesDone_).arg(synthFamiliesTotal_));
    } else {
        synthMeta_->setText(tr("Elapsed %1").arg(clockStr));
    }
    synthMeta_->setVisible(true);
}

void DesignArea::startSynthProcess(const QStringList &args, const QString &label) {
    if (synthProc_) return;

    synthOutBuf_.clear();
    synthErrBuf_.clear();
    synthErrTail_.clear();
    synthTotalTicks_ = 0;
    synthDoneTicks_ = 0;
    synthFamiliesTotal_ = 0;
    synthFamiliesDone_ = 0;
    synthClock_.start();
    synthTick_.start();
    synthRunBtn_->setEnabled(false);
    synthStopBtn_->setEnabled(true);
    synthWriteBtn_->setEnabled(false);
    synthProgress_->setRange(0, 0);  // indeterminate until first progress event arrives
    synthProgress_->setVisible(true);
    updateSynthElapsed();
    synthPlate_->setStatus(tr("SOLVING"));
    synthPlate_->setAttention(true);
    synthStatus_->setText(benchMission_.isEmpty() ? tr("Optimising %1…").arg(label)
                                                  : tr("Optimising %1 for the mission of %2…").arg(label, benchMissionOf_));

    auto *proc = new QProcess(this);
    synthProc_ = proc;
    proc->setWorkingDirectory(paths::repoRoot());

    connect(proc, &QProcess::readyReadStandardOutput, this, [this, proc]() {
        if (proc == synthProc_) synthOutBuf_.append(proc->readAllStandardOutput());
    });
    connect(proc, &QProcess::readyReadStandardError, this, &DesignArea::handleSynthStderr);
    connect(proc, &QProcess::finished, this, [this, proc](int code, QProcess::ExitStatus) {
        if (proc == synthProc_) {
            synthOutBuf_.append(proc->readAllStandardOutput());
            handleSynthStderr();
            synthProc_ = nullptr;
        } else {
            proc->deleteLater();
            return;
        }
        proc->deleteLater();
        synthTick_.stop();
        updateSynthElapsed();
        synthRunBtn_->setEnabled(true);
        synthStopBtn_->setEnabled(false);
        synthPlate_->setAttention(false);

        QJsonParseError err;
        const QJsonDocument doc = QJsonDocument::fromJson(synthOutBuf_, &err);
        // synth exits 1 when no family is feasible, yet still emits valid JSON with diagnostics
        if (err.error == QJsonParseError::NoError && doc.isObject()) {
            synthProgress_->setRange(0, 100);
            synthProgress_->setValue(100);
            showSynthResults(doc.object());
            return;
        }
        synthProgress_->setVisible(false);
        synthPlate_->setStatus(tr("FAILED"));
        const QString why = synthErrTail_.isEmpty() ? tr("exit code %1").arg(code) : synthErrTail_.join(QLatin1Char('\n'));
        synthStatus_->setText(tr("Synthesis failed: %1").arg(why));
    });
    connect(proc, &QProcess::errorOccurred, this, [this, proc](QProcess::ProcessError e) {
        if (e != QProcess::FailedToStart || proc != synthProc_) return;
        synthProc_ = nullptr;
        proc->deleteLater();
        synthTick_.stop();
        synthRunBtn_->setEnabled(true);
        synthStopBtn_->setEnabled(false);
        synthProgress_->setVisible(false);
        synthMeta_->setVisible(false);
        synthPlate_->setAttention(false);
        synthPlate_->setStatus(tr("ERROR"));
        synthStatus_->setText(tr("Cannot start %1").arg(paths::python()));
    });
    proc->start(paths::python(), args);
}

void DesignArea::stopSynth() {
    if (!synthProc_) return;
    QProcess *proc = std::exchange(synthProc_, nullptr);
    proc->disconnect(this);
    proc->kill();
    proc->deleteLater();
    synthTick_.stop();
    synthRunBtn_->setEnabled(true);
    synthStopBtn_->setEnabled(false);
    synthProgress_->setVisible(false);
    synthMeta_->setVisible(false);
    synthPlate_->setAttention(false);
    synthPlate_->setStatus(tr("STOPPED"));
    synthStatus_->setText(tr("Synthesis stopped."));
}

void DesignArea::handleSynthStderr() {
    if (!synthProc_) return;
    synthErrBuf_.append(synthProc_->readAllStandardError());
    while (true) {
        const int nl = synthErrBuf_.indexOf('\n');
        if (nl < 0) break;
        const QByteArray raw = synthErrBuf_.left(nl).trimmed();
        synthErrBuf_.remove(0, nl + 1);
        if (raw.isEmpty()) continue;
        QJsonParseError err;
        const QJsonDocument doc = QJsonDocument::fromJson(raw, &err);
        if (err.error == QJsonParseError::NoError && doc.isObject()) {
            const QJsonObject ev = doc.object();
            const QString kind = ev.value(QStringLiteral("event")).toString();
            const QString fam = ev.value(QStringLiteral("family")).toString().replace(QLatin1Char('_'), QLatin1Char(' '));
            const QString foil = ev.value(QStringLiteral("airfoil")).toString();
            if (kind == QStringLiteral("family_start")) {
                ++synthFamiliesTotal_;
                const int nFoils = int(ev.value(QStringLiteral("airfoils")).toArray().size());
                const int starts = std::max(1, ev.value(QStringLiteral("starts")).toInt(1));
                synthTotalTicks_ += std::max(1, nFoils) * starts;
                synthProgress_->setRange(0, synthTotalTicks_);
                synthProgress_->setValue(synthDoneTicks_);
                synthPlate_->setStatus(QStringLiteral("%1 / %2").arg(synthDoneTicks_).arg(synthTotalTicks_));
                updateSynthElapsed();
            } else if (kind == QStringLiteral("start_done")) {
                ++synthDoneTicks_;
                if (synthTotalTicks_ > 0) {
                    synthProgress_->setRange(0, synthTotalTicks_);
                    synthProgress_->setValue(std::min(synthDoneTicks_, synthTotalTicks_));
                    synthPlate_->setStatus(QStringLiteral("%1 / %2").arg(synthDoneTicks_).arg(synthTotalTicks_));
                }
                const int st = ev.value(QStringLiteral("start")).toInt();
                const int nst = ev.value(QStringLiteral("starts")).toInt();
                synthStatus_->setText(tr("Solved %1 · %2 (start %3/%4 · %5/%6)")
                                          .arg(fam, foil)
                                          .arg(st)
                                          .arg(nst)
                                          .arg(synthDoneTicks_)
                                          .arg(std::max(synthTotalTicks_, synthDoneTicks_)));
            } else if (kind == QStringLiteral("stage")) {
                const QString stage = ev.value(QStringLiteral("stage")).toString();
                synthStatus_->setText(tr("%1 %2 (%3)…").arg(stage.toUpper(), fam, foil));
            } else if (kind == QStringLiteral("family_done")) {
                ++synthFamiliesDone_;
                updateSynthElapsed();
                synthStatus_->setText(tr("Finished %1 (%2 s)").arg(fam, f(ev.value(QStringLiteral("seconds")).toDouble(), 1)));
            }
        } else {
            synthErrTail_.append(QString::fromUtf8(raw));
            while (synthErrTail_.size() > 4) synthErrTail_.removeFirst();
        }
    }
}

void DesignArea::showSynthResults(const QJsonObject &root) {
    synthRanking_ = root.value(QStringLiteral("ranking")).toArray();
    synthRank_->setRowCount(int(synthRanking_.size()));
    double totalSec = 0.0;
    int feasibleCount = 0;

    for (int i = 0; i < int(synthRanking_.size()); ++i) {
        const QJsonObject item = synthRanking_[i].toObject();
        const bool ok = item.value(QStringLiteral("ok")).toBool();
        if (ok) ++feasibleCount;
        totalSec += item.value(QStringLiteral("seconds")).toDouble();

        const QString fam = item.value(QStringLiteral("family")).toString().toUpper().replace(QLatin1Char('_'), QLatin1Char(' '));
        const QString foil = item.value(QStringLiteral("airfoil")).toString();
        const QJsonObject mt = item.value(QStringLiteral("metrics")).toObject();
        const QJsonObject cert = item.value(QStringLiteral("certificate")).toObject();
        const QJsonObject ver = item.value(QStringLiteral("verification")).toObject();

        QString certText = tr("INFEASIBLE");
        QColor certCol = kSignal;
        if (ok) {
            const QString verdict = cert.value(QStringLiteral("verdict")).toString();
            if (verdict.contains(QStringLiteral("strict"))) {
                certText = tr("STRICT MIN");
                certCol = kAcid;
            } else if (!verdict.isEmpty()) {
                certText = verdict.toUpper();
                certCol = kWarn;
            } else {
                certText = tr("FEASIBLE");
                certCol = kWarn;
            }
        }

        QString verText = tr("—");
        QColor verCol = kDim;
        if (ok && !ver.isEmpty()) {
            const bool vok = ver.value(QStringLiteral("ok")).toBool();
            verText = vok ? tr("VERIFIED") : tr("BAD");
            verCol = vok ? kAcid : kSignal;
        }

        const QString massStr = mt.contains(QStringLiteral("mass_kg")) ? QStringLiteral("%1 kg").arg(f(mt.value(QStringLiteral("mass_kg")).toDouble(), 2)) : tr("—");
        const QString endStr = mt.contains(QStringLiteral("endurance_min")) ? QStringLiteral("%1 min").arg(f(mt.value(QStringLiteral("endurance_min")).toDouble(), 0)) : tr("—");

        auto put = [&](int col, const QString &text, const QColor &color, Qt::Alignment align = Qt::AlignLeft | Qt::AlignVCenter) {
            auto *cell = new QTableWidgetItem(text);
            cell->setForeground(QBrush(color));
            cell->setTextAlignment(align);
            synthRank_->setItem(i, col, cell);
        };
        put(0, QString::number(i + 1), ok ? kDim : kSignal, Qt::AlignCenter);
        put(1, fam, ok ? kBone : kDim);
        put(2, foil.isEmpty() ? tr("—") : foil, kDim);
        put(3, massStr, ok ? kBone : kDim, Qt::AlignRight | Qt::AlignVCenter);
        put(4, endStr, ok ? kBone : kDim, Qt::AlignRight | Qt::AlignVCenter);
        put(5, certText, certCol, Qt::AlignCenter);
        put(6, verText, verCol, Qt::AlignCenter);
    }

    synthPlate_->setStatus(tr("%1/%2 FEASIBLE · %3 S").arg(feasibleCount).arg(synthRanking_.size()).arg(f(totalSec, 1)));
    const QString firstMsg = synthRanking_.isEmpty() ? QString() : synthRanking_[0].toObject().value(QStringLiteral("message")).toString();
    synthStatus_->setText(feasibleCount > 0
                              ? tr("Done in %1 s: %2 of %3 families feasible. Pick any row to inspect or write to fleet.")
                                    .arg(f(totalSec, 1))
                                    .arg(feasibleCount)
                                    .arg(synthRanking_.size())
                              : (firstMsg.isEmpty()
                                     ? tr("No feasible design found for these constraints; inspect the closest miss on the right.")
                                     : firstMsg));
    if (synthRank_->rowCount() > 0) {
        synthRank_->selectRow(0);
        showSynthDetail(0);
    }
}

void DesignArea::showSynthDetail(int row) {
    if (row < 0 || row >= synthRanking_.size()) return;
    const QJsonObject item = synthRanking_[row].toObject();
    const bool ok = item.value(QStringLiteral("ok")).toBool();
    const QString famRaw = item.value(QStringLiteral("family")).toString();
    const QString fam = famRaw.toUpper().replace(QLatin1Char('_'), QLatin1Char(' '));
    const QString famDoc = item.value(QStringLiteral("family_doc")).toString();
    const QString foil = item.value(QStringLiteral("airfoil")).toString();
    const QJsonObject obj = item.value(QStringLiteral("objective")).toObject();
    const QJsonObject mt = item.value(QStringLiteral("metrics")).toObject();
    const QJsonObject cert = item.value(QStringLiteral("certificate")).toObject();
    const QJsonObject multi = item.value(QStringLiteral("multistart")).toObject();
    const QJsonObject ver = item.value(QStringLiteral("verification")).toObject();
    const QJsonObject dyn = item.value(QStringLiteral("dynamics")).toObject();

    synthHead_->setText(QStringLiteral("<span style='font-size:15pt;color:%1'>%2</span>&nbsp;&nbsp;"
                                       "<span style='color:%3'>%4 · %5 · %6</span><br>"
                                       "<span style='color:%7'>%8</span>")
                            .arg(kBone.name(), esc(fam), ok ? kAcid.name() : kSignal.name(),
                                 esc(foil.isEmpty() ? tr("NO AIRFOIL") : foil.toUpper()),
                                 esc(obj.value(QStringLiteral("kind")).toString().toUpper().replace(QLatin1Char('_'), QLatin1Char(' '))),
                                 ok ? tr("OPTIMUM") : tr("INFEASIBLE"), kDim.name(), esc(famDoc)));

    // Suggest a default codename if the box is empty (e.g. FWS for flying_wing, CVS for conventional)
    if (synthCode_->text().isEmpty() && !famRaw.isEmpty()) {
        QString defCode = QStringLiteral("SYN");
        if (famRaw == QStringLiteral("flying_wing")) defCode = QStringLiteral("FWS");
        else if (famRaw == QStringLiteral("conventional")) defCode = QStringLiteral("CVS");
        else if (famRaw == QStringLiteral("twin_boom")) defCode = QStringLiteral("TBS");
        else if (famRaw == QStringLiteral("canard")) defCode = QStringLiteral("CNS");
        else if (famRaw == QStringLiteral("delta")) defCode = QStringLiteral("DLS");
        synthCode_->setText(defCode);
    }
    synthWriteBtn_->setEnabled(ok && synthCode_->text().size() >= 2);

    // Draw planform from `model` (same shape as `show --json`) and overlay NP from metrics
    const QJsonObject mdl = item.value(QStringLiteral("model")).toObject();
    const QJsonArray surfs = mdl.value(QStringLiteral("surfaces")).toArray();
    const double cgX = mdl.contains(QStringLiteral("cg_x")) ? mdl.value(QStringLiteral("cg_x")).toDouble()
                                                            : mt.value(QStringLiteral("x_cg_m")).toDouble();
    synthPlan_->setModel(surfs, cgX);
    if (!surfs.isEmpty() && mt.contains(QStringLiteral("x_np_m"))) {
        QJsonObject stab;
        stab.insert(QStringLiteral("x_np"), mt.value(QStringLiteral("x_np_m")).toDouble());
        QJsonObject rep;
        rep.insert(QStringLiteral("stability"), stab);
        synthPlan_->setReport(rep);
    }

    auto rowHtml = [](const QString &k, const QString &v, const QString &cls = QString()) {
        return QStringLiteral("<tr><th>%1</th><td class='%3'>%2</td></tr>").arg(k, v, cls);
    };

    QString h;
    // 1. Certificate
    h += QStringLiteral("<h3>OPTIMALITY CERTIFICATE</h3>");
    if (!ok) {
        h += QStringLiteral("<div class='bad'>■ %1</div>").arg(esc(item.value(QStringLiteral("message")).toString()));
    } else if (!cert.isEmpty()) {
        const QString verdict = cert.value(QStringLiteral("verdict")).toString();
        const bool strict = verdict.contains(QStringLiteral("strict"));
        h += QStringLiteral("<div class='%1'>■ %2</div>").arg(strict ? QStringLiteral("ok") : QStringLiteral("warn"), esc(verdict));
        h += QStringLiteral("<table>");
        h += rowHtml(tr("STATIONARITY"), QString::number(cert.value(QStringLiteral("stationarity")).toDouble(), 'e', 2),
                     cert.value(QStringLiteral("stationarity")).toDouble() < 1e-3 ? QStringLiteral("ok") : QStringLiteral("warn"));
        h += rowHtml(tr("SECOND ORDER"), esc(cert.value(QStringLiteral("second_order")).toString()));
        if (!multi.isEmpty()) {
            const double agr = multi.value(QStringLiteral("agreement")).toDouble() * 100.0;
            h += rowHtml(tr("MULTISTART"), QStringLiteral("%1 % of starts reached this optimum").arg(f(agr, 0)),
                         agr >= 50.0 ? QStringLiteral("ok") : QStringLiteral("warn"));
        }
        h += rowHtml(tr("SOLVE TIME"), QStringLiteral("%1 s").arg(f(item.value(QStringLiteral("seconds")).toDouble(), 1)));
        h += QStringLiteral("</table>");
    }

    // 2. Binding constraints & multipliers ("what is costing you mass")
    h += QStringLiteral("<h3>WHAT IS COSTING YOU · BINDING CONSTRAINTS</h3>");
    const QJsonObject mults = cert.value(QStringLiteral("multipliers")).toObject();
    const QJsonObject cons = item.value(QStringLiteral("constraints")).toObject();
    struct CostRow { QString name; double lam; double slack; bool hasLam; };
    QList<CostRow> costs;
    for (auto it = mults.begin(); it != mults.end(); ++it) {
        const double lam = it.value().toDouble();
        const double sl = cons.contains(it.key()) ? cons.value(it.key()).toDouble() : 0.0;
        costs.append({it.key(), lam, sl, true});
    }
    if (costs.isEmpty()) {
        for (auto it = cons.begin(); it != cons.end(); ++it) {
            const double sl = it.value().toDouble();
            if (sl > -1e-3) costs.append({it.key(), 0.0, sl, false});
        }
    }
    std::sort(costs.begin(), costs.end(), [](const CostRow &a, const CostRow &b) {
        if (a.hasLam != b.hasLam) return a.hasLam;
        if (a.hasLam) return std::abs(a.lam) > std::abs(b.lam);
        return a.slack > b.slack;
    });
    if (costs.isEmpty()) {
        h += QStringLiteral("<div class='dim'>· interior optimum (no active constraints)</div>");
    } else {
        h += QStringLiteral("<table><tr><th>CONSTRAINT / BOUND</th><th>MULTIPLIER λ</th><th>MARGIN g</th></tr>");
        for (const CostRow &c : costs) {
            const QString cls = c.slack > 1e-4 ? QStringLiteral("bad") : (c.lam > 0.01 ? QStringLiteral("warn") : QString());
            h += QStringLiteral("<tr><td>%1</td><td class='%2'>%3</td><td class='dim'>%4</td></tr>")
                     .arg(esc(c.name), cls, c.hasLam ? f(c.lam, 4) : tr("—"), QString::number(c.slack, 'f', 4));
        }
        h += QStringLiteral("</table>");
    }

    // 3. Optimal airframe & performance metrics
    if (!mt.isEmpty()) {
        h += QStringLiteral("<h3>PERFORMANCE &amp; GEOMETRY</h3><table>");
        h += rowHtml(tr("TAKE-OFF MASS"), QStringLiteral("%1 kg (battery %2 kg · %3 Wh)")
                                              .arg(f(mt.value(QStringLiteral("mass_kg")).toDouble(), 3),
                                                   f(mt.value(QStringLiteral("battery_kg")).toDouble(), 3),
                                                   f(mt.value(QStringLiteral("battery_wh")).toDouble(), 0)),
                     QStringLiteral("ok"));
        h += rowHtml(tr("WING"), QStringLiteral("span %1 m · area %2 m² · AR %3 · chords %4 / %5 mm")
                                     .arg(f(mt.value(QStringLiteral("span_m")).toDouble(), 2),
                                          f(mt.value(QStringLiteral("wing_area_m2")).toDouble(), 3),
                                          f(mt.value(QStringLiteral("aspect_ratio")).toDouble(), 1),
                                          f(mt.value(QStringLiteral("root_chord_m")).toDouble() * 1000.0, 0),
                                          f(mt.value(QStringLiteral("tip_chord_m")).toDouble() * 1000.0, 0)));
        h += rowHtml(tr("BALANCE"), QStringLiteral("CG %1 mm · NP %2 mm · static margin %3 %")
                                        .arg(f(mt.value(QStringLiteral("x_cg_m")).toDouble() * 1000.0, 0),
                                             f(mt.value(QStringLiteral("x_np_m")).toDouble() * 1000.0, 0),
                                             f(mt.value(QStringLiteral("static_margin")).toDouble() * 100.0, 1)));
        h += rowHtml(tr("TRIM"), QStringLiteral("knob %1° at α %2°")
                                     .arg(f(mt.value(QStringLiteral("trim_knob_deg")).toDouble(), 2),
                                          f(mt.value(QStringLiteral("trim_alpha_deg")).toDouble(), 1)));
        h += rowHtml(tr("STALL"), QStringLiteral("%1 m/s · CLmax %2 · first at %3 % span")
                                      .arg(f(mt.value(QStringLiteral("v_stall")).toDouble(), 1),
                                           f(mt.value(QStringLiteral("cl_max")).toDouble(), 2),
                                           f(mt.value(QStringLiteral("stall_station")).toDouble() * 100.0, 0)));
        h += rowHtml(tr("CRUISE / LOITER"), QStringLiteral("%1 m/s · L/D %2 · %3 W")
                                                .arg(f(mt.value(QStringLiteral("v_op")).toDouble(), 1),
                                                     f(mt.value(QStringLiteral("ld_op")).toDouble(), 1),
                                                     f(mt.value(QStringLiteral("p_op_w")).toDouble(), 0)));
        h += rowHtml(tr("ENDURANCE / RANGE"), QStringLiteral("%1 min · %2 km")
                                                  .arg(f(mt.value(QStringLiteral("endurance_min")).toDouble(), 0),
                                                       f(mt.value(QStringLiteral("range_km")).toDouble(), 1)),
                     QStringLiteral("ok"));
        h += rowHtml(tr("PROPULSION"), QStringLiteral("motor %1 W · static thrust %2 N")
                                           .arg(f(mt.value(QStringLiteral("p_max_w")).toDouble(), 0),
                                                f(mt.value(QStringLiteral("static_thrust_n")).toDouble(), 1)));
        h += rowHtml(tr("LATERAL"), QStringLiteral("Cn_β %1 · Cl_β %2")
                                        .arg(f(mt.value(QStringLiteral("cn_beta")).toDouble(), 3),
                                             f(mt.value(QStringLiteral("cl_beta")).toDouble(), 3)));
        h += QStringLiteral("</table>");
    }

    // 4. Design variables
    const QJsonArray vars = item.value(QStringLiteral("variables")).toArray();
    if (!vars.isEmpty()) {
        h += QStringLiteral("<h3>DESIGN VARIABLES</h3><table><tr><th>VARIABLE</th><th>VALUE</th><th>BOUNDS</th></tr>");
        for (const QJsonValue &vv : vars) {
            const QJsonObject v = vv.toObject();
            const double val = v.value(QStringLiteral("value")).toDouble();
            const double lo = v.value(QStringLiteral("lo")).toDouble();
            const double hi = v.value(QStringLiteral("hi")).toDouble();
            const double span = std::max(1e-9, hi - lo);
            const bool atBound = (val - lo) / span < 1e-3 || (hi - val) / span < 1e-3;
            const QString unit = v.value(QStringLiteral("unit")).toString();
            h += QStringLiteral("<tr><td>%1</td><td class='%2'>%3%4</td><td class='dim'>[%5, %6]</td></tr>")
                     .arg(esc(v.value(QStringLiteral("name")).toString()), atBound ? QStringLiteral("warn") : QString(),
                          QString::number(val, 'g', 4), unit.isEmpty() ? QString() : QLatin1Char(' ') + esc(unit),
                          QString::number(lo, 'g', 4), QString::number(hi, 'g', 4));
        }
        h += QStringLiteral("</table>");
    }

    // 5. Fine-mesh VLM verification
    if (!ver.isEmpty()) {
        const bool vok = ver.value(QStringLiteral("ok")).toBool();
        h += QStringLiteral("<h3>FINE-MESH VLM VERIFICATION</h3><div class='%1'>■ %2</div>")
                 .arg(vok ? QStringLiteral("ok") : QStringLiteral("bad"), vok ? tr("PASS: fine lattice agrees with optimizer") : tr("MISMATCH: review rows marked BAD"));
        h += QStringLiteral("<table><tr><th>METRIC</th><th>SYNTH</th><th>ANALYSE</th><th>DIFF</th><th>STATUS</th></tr>");
        for (const QJsonValue &rv : ver.value(QStringLiteral("rows")).toArray()) {
            const QJsonObject r = rv.toObject();
            const bool rok = r.value(QStringLiteral("ok")).toBool();
            const bool hasErr = !r.value(QStringLiteral("error")).isNull() && r.contains(QStringLiteral("error"));
            const QString synthStr = r.value(QStringLiteral("synth")).isNull() ? tr("—") : QString::number(r.value(QStringLiteral("synth")).toDouble(), 'g', 4);
            const QString anaStr = r.value(QStringLiteral("analyse")).isString()
                                       ? esc(r.value(QStringLiteral("analyse")).toString())
                                       : (r.value(QStringLiteral("analyse")).isNull() ? tr("—") : QString::number(r.value(QStringLiteral("analyse")).toDouble(), 'g', 4));
            const QString errStr = hasErr ? QStringLiteral("%1%2 %").arg(r.value(QStringLiteral("error")).toDouble() >= 0 ? QStringLiteral("+") : QString())
                                                .arg(f(r.value(QStringLiteral("error")).toDouble() * 100.0, 1))
                                          : tr("—");
            h += QStringLiteral("<tr><td>%1</td><td>%2</td><td>%3</td><td class='dim'>%4</td><td class='%5'>%6</td></tr>")
                     .arg(esc(r.value(QStringLiteral("what")).toString()), synthStr, anaStr, errStr,
                          rok ? QStringLiteral("ok") : QStringLiteral("bad"), rok ? tr("OK") : tr("BAD"));
        }
        h += QStringLiteral("</table>");
        for (const QJsonValue &w : ver.value(QStringLiteral("warnings")).toArray())
            h += QStringLiteral("<div class='warn'>■ %1</div>").arg(esc(w.toString()));
    }

    // 6. 6-DoF dynamic modes (populated once dynamics is attached to synth JSON)
    if (!dyn.isEmpty()) {
        h += QStringLiteral("<h3>6-DoF DYNAMIC MODES</h3><table><tr><th>MODE</th><th>ωn</th><th>ζ</th><th>T½ / T₂</th><th>STATUS</th></tr>");
        struct ModeDef { const char *key; QString label; };
        const QList<ModeDef> defs = {
            {"short_period", tr("SHORT PERIOD")},
            {"phugoid", tr("PHUGOID")},
            {"dutch_roll", tr("DUTCH ROLL")},
            {"roll", tr("ROLL SUBSIDENCE")},
            {"spiral", tr("SPIRAL")},
        };
        for (const ModeDef &md : defs) {
            const QJsonObject m = dyn.value(QLatin1String(md.key)).toObject();
            if (m.isEmpty()) continue;
            const bool stable = m.value(QStringLiteral("stable")).toBool(m.value(QStringLiteral("real")).toDouble() < 0.0);
            const double th = m.value(QStringLiteral("t_half_or_t_double")).toDouble();
            const QString tStr = m.value(QStringLiteral("t_half_or_t_double")).isNull()
                                     ? tr("∞")
                                     : QStringLiteral("%1 %2 s").arg(stable ? tr("T½") : tr("T₂"), f(th, 2));
            const QString cls = stable ? QStringLiteral("ok") : (QLatin1String(md.key) == QLatin1String("spiral") && th >= 12.0 ? QStringLiteral("warn") : QStringLiteral("bad"));
            h += QStringLiteral("<tr><td>%1</td><td>%2 rad/s</td><td>%3</td><td>%4</td><td class='%5'>%6</td></tr>")
                     .arg(md.label, f(m.value(QStringLiteral("omega_n")).toDouble(), 2), f(m.value(QStringLiteral("zeta")).toDouble(), 2),
                          tStr, cls, stable ? tr("STABLE") : tr("DIVERGENT"));
        }
        h += QStringLiteral("</table>");
        const QJsonObject iner = dyn.value(QStringLiteral("inertia")).toObject();
        if (!iner.isEmpty()) {
            h += QStringLiteral("<div class='dim'>Inertia (kg·m²): Ixx %1 · Iyy %2 · Izz %3</div>")
                     .arg(f(iner.value(QStringLiteral("ixx")).toDouble(), 4),
                          f(iner.value(QStringLiteral("iyy")).toDouble(), 4),
                          f(iner.value(QStringLiteral("izz")).toDouble(), 4));
        }
        for (const QJsonValue &w : dyn.value(QStringLiteral("warnings")).toArray())
            h += QStringLiteral("<div class='warn'>■ %1</div>").arg(esc(w.toString()));
    }

    synthInfo_->setHtml(h);
}

void DesignArea::writeSynthesized() {
    const int row = synthRank_->currentRow();
    if (row < 0 || row >= synthRanking_.size()) return;
    const QJsonObject item = synthRanking_[row].toObject();
    if (!item.value(QStringLiteral("ok")).toBool()) return;
    const QString code = synthCode_->text().trimmed().toUpper();
    if (code.size() < 2) {
        QMessageBox::warning(this, tr("WRITE MODEL"), tr("Enter a 2-8 character uppercase code name first."));
        return;
    }

    const QString toml = item.value(QStringLiteral("model_toml")).toString();
    if (toml.isEmpty()) {
        synthStatus_->setText(tr("Selected result has no TOML payload to write."));
        return;
    }

    const QString dirPath = fleetDir() + QStringLiteral("/models/") + code;
    QDir().mkpath(dirPath);
    const QStringList revs = QDir(dirPath).entryList({QStringLiteral("rev-*.toml")}, QDir::Files, QDir::Name);
    const int nextRev = int(revs.size()) + 1;

    QString text = toml;
    text = setModelField(text, QStringLiteral("codename"), tomlString(code));
    text = setModelField(text, QStringLiteral("revision"), QString::number(nextRev));
    text = setModelField(text, QStringLiteral("date"), tomlString(QDate::currentDate().toString(Qt::ISODate)));

    const QString fam = item.value(QStringLiteral("family")).toString();
    const QString header = QStringLiteral("# %1 rev %2: synthesised by swarmnet.design synth (%3).\n"
                                          "# Masses are model estimates: weigh real parts and add a new revision.\n\n")
                               .arg(code)
                               .arg(nextRev)
                               .arg(fam);
    text = header + text;

    const QString path = dirPath + QStringLiteral("/rev-%1.toml").arg(nextRev, 3, 10, QLatin1Char('0'));
    QFile out(path);
    if (!out.open(QIODevice::WriteOnly)) {
        QMessageBox::warning(this, tr("WRITE MODEL"), tr("Could not write %1").arg(path));
        return;
    }
    out.write(text.toUtf8());
    out.close();

    synthWrittenCode_ = code;
    synthWrittenRev_ = nextRev;
    synthAeroBtn_->setEnabled(true);
    synthStatus_->setText(tr("Saved %1 rev %2 to %3").arg(code).arg(nextRev).arg(path));
    refresh();
}
