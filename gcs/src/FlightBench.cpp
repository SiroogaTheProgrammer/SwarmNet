#include "FlightBench.h"

#include "Figures.h"
#include "Plate.h"
#include "Py.h"
#include "Theme.h"

#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QLabel>
#include <QPointer>
#include <QProcess>
#include <QPushButton>
#include <QSpinBox>
#include <QSplitter>
#include <QTextBrowser>
#include <QVBoxLayout>
#include <cmath>
#include <utility>

using namespace theme;

namespace {
// design/sixdof.py MANEUVERS, with what each one shows
const struct { const char *key, *label, *tip; double seconds; } kManeuvers[] = {
    {"elevator-doublet", QT_TR_NOOP("Elevator doublet"), QT_TR_NOOP("Short-period pitch response: how fast and how well damped the nose settles"), 6},
    {"phugoid", QT_TR_NOOP("Phugoid"), QT_TR_NOOP("A short pitch pulse, then hands off: the slow speed-height exchange"), 60},
    {"elevator-pulse", QT_TR_NOOP("Pull-up"), QT_TR_NOOP("One second of up elevator"), 10},
    {"aileron-doublet", QT_TR_NOOP("Aileron doublet"), QT_TR_NOOP("Roll response and the dutch roll it excites"), 10},
    {"aileron-step", QT_TR_NOOP("Bank and release"), QT_TR_NOOP("Roll in, let go: the spiral mode decides whether the bank grows"), 30},
    {"rudder-doublet", QT_TR_NOOP("Rudder doublet"), QT_TR_NOOP("Dutch roll: yaw and roll oscillation after a rudder kick"), 12},
    {"throttle-step", QT_TR_NOOP("Throttle step"), QT_TR_NOOP("20 % more power: the aircraft climbs through a phugoid"), 30},
    {"stall", QT_TR_NOOP("Stall and release"), QT_TR_NOOP("Power off, full up elevator for 4 s, then let go: the lift break and the recovery"), 20},
    {"landing", QT_TR_NOOP("Glide to land"), QT_TR_NOOP("From the steady power-off glide at 8 m to the ground. With landing gear the landing pilot flares onto the main wheels and brakes; without, hands off to the belly slide (ground effect cushions the touchdown or drops the nose)"), 20},
    {"takeoff", QT_TR_NOOP("Take-off"), QT_TR_NOOP("Needs landing gear. From rest, full power, nose held down to rotation at 1.1× stall speed, lift-off and the climb over a 15 m obstacle"), 40},
    {"spin", QT_TR_NOOP("Spin entry"), QT_TR_NOOP("Power off, full up elevator and full rudder for 4 s, then let go: wing drop, an incipient spin and the hands-off recovery"), 15},
    {"developed-spin", QT_TR_NOOP("Developed spin"), QT_TR_NOOP("Pro-spin held 10 s until the spin settles, then the standard recovery: full opposite rudder, stick forward"), 24},
    {"none", QT_TR_NOOP("Hands off"), QT_TR_NOOP("Trimmed and left alone (add turbulence to see the gust response)"), 30},
};

bool isWheel(const QString &part) {
    return part.contains(QStringLiteral("gear")) || part.contains(QStringLiteral("wheel"));
}

// a take-off run's result (sixdof._takeoff) as one line
QString takeoffText(const QJsonObject &to) {
    if (!to.value(QStringLiteral("cleared")).toBool() && !to.value(QStringLiteral("liftoff_s")).isDouble())
        return QCoreApplication::translate("FlightBench", "Take-off: does not lift off");
    QString s = QCoreApplication::translate("FlightBench", "Take-off: rotate at %1 m/s after %2 m · lift-off at %3 m/s after %4 m")
                    .arg(QString::number(to.value(QStringLiteral("v_r")).toDouble(), 'f', 1), QString::number(to.value(QStringLiteral("rotate_at_m")).toDouble(), 'f', 1),
                         QString::number(to.value(QStringLiteral("liftoff_mps")).toDouble(), 'f', 1), QString::number(to.value(QStringLiteral("ground_roll_m")).toDouble(), 'f', 1));
    if (to.value(QStringLiteral("cleared")).toBool())
        s += QCoreApplication::translate("FlightBench", " · %1 m up after %2 m (%3 s) · climbing %4 m/s")
                 .arg(QString::number(to.value(QStringLiteral("obstacle_m")).toDouble(), 'f', 0), QString::number(to.value(QStringLiteral("distance_m")).toDouble(), 'f', 1),
                      QString::number(to.value(QStringLiteral("time_s")).toDouble(), 'f', 1), QString::number(to.value(QStringLiteral("climb_mps")).toDouble(), 'f', 1));
    else
        s += QCoreApplication::translate("FlightBench", " · does not clear %1 m").arg(QString::number(to.value(QStringLiteral("obstacle_m")).toDouble(), 'f', 0));
    if (to.value(QStringLiteral("tail_strike")).toBool()) s += QCoreApplication::translate("FlightBench", " · TAIL STRIKE");
    if (to.value(QStringLiteral("prop_strike")).toBool()) s += QCoreApplication::translate("FlightBench", " · PROP STRIKE");
    return s;
}

QTextBrowser *infoBox() {
    auto *t = new QTextBrowser;
    t->setFrameShape(QFrame::NoFrame);
    t->viewport()->setAutoFillBackground(false);
    t->setOpenLinks(false);
    t->setFont(ui(10.5));
    t->document()->setDefaultStyleSheet(QStringLiteral(
        "table { border-collapse: collapse; } td, th { padding: 2px 10px 2px 0; } th { color: %1; text-align: left; font-weight: normal; }"
        "h3 { color: %1; font-size: 9pt; font-weight: normal; margin: 12px 0 4px 0; } .ok { color: %2; } .bad { color: %3; } .warn { color: %4; } .dim { color: %1; }")
        .arg(kDim.name(), kSuccess.name(), kSignal.name(), kWarn.name()));
    return t;
}
QString num(double v, int prec = 2) {
    const double r = std::pow(10.0, prec);
    v = std::round(v * r) / r;
    return QString::number(v == 0.0 ? 0.0 : v, 'f', prec);  // no "-0.0"
}
QString esc(const QString &s) { return s.toHtmlEscaped(); }
QString levelClass(int level) { return level <= 1 ? QStringLiteral("ok") : level == 2 ? QStringLiteral("warn") : QStringLiteral("bad"); }

QList<QPointF> series(const QJsonObject &run, const QString &key, double scale = 1.0, double offset = 0.0) {
    const QJsonArray t = run.value(QStringLiteral("t")).toArray();
    const QJsonArray y = run.value(QStringLiteral("series")).toObject().value(key).toArray();
    QList<QPointF> pts;
    pts.reserve(t.size());
    for (int i = 0; i < t.size() && i < y.size(); ++i) pts << QPointF(t[i].toDouble(), y[i].toDouble() * scale + offset);
    return pts;
}
}  // namespace

FlightBench::FlightBench(QWidget *parent) : QWidget(parent) {
    auto *row = new QHBoxLayout(this);
    row->setContentsMargins(0, 0, 0, 0);
    auto *split = new QSplitter(Qt::Horizontal);
    split->setChildrenCollapsible(false);
    row->addWidget(split);

    // ---------------------------------------------------------------- left: what to fly
    auto *left = new Plate(tr("Flight test"));
    left->setMinimumWidth(270);
    head_ = new QLabel(tr("Open an aircraft first."));
    head_->setWordWrap(true);
    head_->setFont(ui(11, 600));
    left->body()->addWidget(head_);
    auto *form = new QFormLayout;
    form->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    form->setVerticalSpacing(6);
    maneuver_ = new QComboBox;
    for (const auto &m : kManeuvers) {
        maneuver_->addItem(tr(m.label), QString::fromLatin1(m.key));
        maneuver_->setItemData(maneuver_->count() - 1, tr(m.tip), Qt::ToolTipRole);
    }
    speed_ = new QDoubleSpinBox;
    speed_->setRange(0, 80);
    speed_->setDecimals(1);
    speed_->setSuffix(tr(" m/s"));
    speed_->setSpecialValueText(tr("trim speed"));
    speed_->setToolTip(tr("Airspeed to trim at before the manoeuvre (0: the hands-off trim speed)"));
    duration_ = new QDoubleSpinBox;
    duration_->setRange(1, 300);
    duration_->setDecimals(0);
    duration_->setSuffix(tr(" s"));
    duration_->setValue(6);
    turbulence_ = new QComboBox;
    turbulence_->addItem(tr("Still air"), QStringLiteral("none"));
    turbulence_->addItem(tr("Light"), QStringLiteral("light"));
    turbulence_->addItem(tr("Moderate"), QStringLiteral("moderate"));
    turbulence_->addItem(tr("Severe"), QStringLiteral("severe"));
    turbulence_->setToolTip(tr("Dryden turbulence (MIL-F-8785C, low altitude), seeded so a run repeats"));
    seed_ = new QSpinBox;
    seed_->setRange(1, 99999);
    seed_->setToolTip(tr("Turbulence seed: the same seed flies the same gusts"));
    flap_ = new QDoubleSpinBox;
    flap_->setRange(0, 25);
    flap_->setDecimals(0);
    flap_->setSuffix(QStringLiteral("°"));
    flap_->setToolTip(tr("Flap setting held through the run (models with flaps)"));
    autopilot_ = new QCheckBox(tr("Attitude hold"));
    autopilot_->setToolTip(tr("Wings level and pitch at trim with a yaw damper; off flies the bare airframe hands-off"));
    form->addRow(tr("Manoeuvre"), maneuver_);
    form->addRow(tr("Speed"), speed_);
    form->addRow(tr("Duration"), duration_);
    form->addRow(tr("Air"), turbulence_);
    form->addRow(tr("Seed"), seed_);
    form->addRow(tr("Flap"), flap_);
    form->addRow(QString(), autopilot_);
    left->body()->addLayout(form);
    connect(maneuver_, &QComboBox::currentIndexChanged, this, [this](int i) {
        if (i >= 0 && i < int(std::size(kManeuvers))) duration_->setValue(kManeuvers[i].seconds);
    });
    auto *btns = new QHBoxLayout;
    flyBtn_ = new QPushButton(tr("Fly"));
    flyBtn_->setProperty("kind", "primary");
    flyBtn_->setToolTip(tr("Trim, then fly the manoeuvre in the nonlinear 6-DOF simulation and plot it"));
    cardBtn_ = new QPushButton(tr("Test card"));
    cardBtn_->setProperty("kind", "secondary");
    cardBtn_->setToolTip(tr("Envelope, modes, handling qualities and every standard manoeuvre (about 2 s)"));
    btns->addWidget(cardBtn_);
    btns->addWidget(flyBtn_, 1);
    left->body()->addLayout(btns);
    replayBtn_ = new QPushButton(tr("Watch in 3D"));
    replayBtn_->setProperty("kind", "secondary");
    replayBtn_->setToolTip(tr("Replay the last run on the 3D model in real time: attitude, control surfaces, props, touchdown"));
    replayBtn_->setEnabled(false);
    left->body()->addWidget(replayBtn_);
    connect(replayBtn_, &QPushButton::clicked, this, [this] {
        if (flown_) emit replayRequested(lastRun_, lastRunTitle());
    });
    status_ = new QLabel;
    status_->setObjectName(QStringLiteral("dim"));
    status_->setWordWrap(true);
    left->body()->addWidget(status_);
    auto *about = new QLabel(tr("Rigid-body 6-DOF from this design's own vortex-lattice derivatives, drag polar, inertia and "
                                "propulsion. Past the stall each wing and tail strip stalls on its own (Viterna), so wings drop "
                                "and spins start, and a deflected surface moves its strips' stall; near the ground the lattice's "
                                "image vortices give ground effect; the props' torque, thrust line and slipstream (jet and "
                                "swirl over the wing and tail) need trimming out, and the blades add their normal force, P-factor "
                                "and gyroscopic moment; the fins stall in strips and the fuselage's "
                                "cross-flow damps a spin, so a held spin settles; a stalled tailplane's wake blankets the fin. "
                                "Landing gear rolls, brakes and steers on sprung tyres; without it the airframe belly-lands on its 3D model's skin. "
                                "Not predicted: a flat spin."));
    about->setObjectName(QStringLiteral("dim"));
    about->setWordWrap(true);
    left->body()->addStretch();
    left->body()->addWidget(about);
    split->addWidget(left);

    // ---------------------------------------------------------------- centre: time histories
    auto *charts = new QWidget;
    auto *grid = new QGridLayout(charts);
    grid->setContentsMargins(0, 0, 0, 0);
    grid->setSpacing(8);
    attitude_ = new ChartView;
    aero_ = new ChartView;
    energy_ = new ChartView;
    controls_ = new ChartView;
    attitude_->setLabels(tr("ATTITUDE"), tr("t, s"), tr("deg"));
    aero_->setLabels(tr("AIRFLOW AND LOAD"), tr("t, s"), tr("deg · g×10"));
    energy_->setLabels(tr("SPEED AND HEIGHT"), tr("t, s"), tr("m/s · m"));
    controls_->setLabels(tr("CONTROLS"), tr("t, s"), tr("deg"));
    grid->addWidget(attitude_, 0, 0);
    grid->addWidget(aero_, 0, 1);
    grid->addWidget(energy_, 1, 0);
    grid->addWidget(controls_, 1, 1);
    auto *chartPlate = new Plate(tr("Time history"));
    chartPlate->body()->addWidget(charts, 1);
    split->addWidget(chartPlate);

    // ---------------------------------------------------------------- right: the card
    auto *right = new Plate(tr("Test card"));
    card_ = infoBox();
    card_->setMinimumWidth(320);
    card_->setHtml(QStringLiteral("<p class='dim'>%1</p>").arg(tr("Run the test card for the envelope, the dynamic modes and their handling-qualities levels.")));
    right->body()->addWidget(card_, 1);
    split->addWidget(right);
    split->setStretchFactor(0, 0);
    split->setStretchFactor(1, 1);
    split->setStretchFactor(2, 0);
    split->setSizes({280, 820, 380});

    connect(flyBtn_, &QPushButton::clicked, this, &FlightBench::fly);
    connect(cardBtn_, &QPushButton::clicked, this, &FlightBench::runCard);
    setBusy(false, QString());
}

void FlightBench::setAircraft(const QString &toml, const QString &label) {
    if (toml == toml_ && label == label_) return;
    toml_ = toml;
    label_ = label;
    stale_ = true;
    flown_ = false;
    head_->setText(label.isEmpty() ? tr("Open an aircraft first.") : label);
    status_->setText(toml.isEmpty() ? QString() : tr("Changed since the last run: run the card again."));
    setBusy(false, status_->text());
}

void FlightBench::setManeuver(const QString &name) {
    const int i = maneuver_->findData(name);
    if (i >= 0) maneuver_->setCurrentIndex(i);
}

void FlightBench::setTurbulence(const QString &level) {
    const int i = turbulence_->findData(level);
    if (i >= 0) turbulence_->setCurrentIndex(i);
}

void FlightBench::setBusy(bool on, const QString &text) {
    flyBtn_->setEnabled(!on && !toml_.isEmpty());
    cardBtn_->setEnabled(!on && !toml_.isEmpty());
    replayBtn_->setEnabled(!on && flown_);
    status_->setText(text);
}

QStringList FlightBench::flyArgs() const {
    QStringList a{QStringLiteral("fly"), QStringLiteral("--stdin"), QStringLiteral("--maneuver"), maneuver_->currentData().toString(),
                  QStringLiteral("--duration"), QString::number(duration_->value()), QStringLiteral("--turbulence"),
                  turbulence_->currentData().toString(), QStringLiteral("--seed"), QString::number(seed_->value())};
    if (speed_->value() > 0) a << QStringLiteral("--speed") << QString::number(speed_->value());
    if (flap_->value() > 0) a << QStringLiteral("--flap") << QString::number(flap_->value());
    if (autopilot_->isChecked()) a << QStringLiteral("--autopilot");
    // about 400 points whatever the length, so long runs stay quick to draw
    a << QStringLiteral("--every") << QString::number(std::max(0.01, duration_->value() / 400.0));
    return a;
}

void FlightBench::fly() {
    if (toml_.isEmpty()) return;
    if (auto *p = qobject_cast<QProcess *>(proc_)) p->kill();
    const int req = ++request_;
    setBusy(true, tr("Flying %1…").arg(maneuver_->currentText().toLower()));
    proc_ = py::jsonInput(this, QStringLiteral("swarmnet.design"), flyArgs(), toml_.toUtf8(), [this, req](const QJsonDocument &doc, const QString &err) {
        if (req != request_) return;
        proc_ = nullptr;
        if (doc.isNull()) {
            setBusy(false, tr("The simulation failed: %1").arg(err));
            return;
        }
        showRun(doc.object());
    });
}

void FlightBench::runCard() {
    if (toml_.isEmpty()) return;
    if (auto *p = qobject_cast<QProcess *>(proc_)) p->kill();
    const int req = ++request_;
    setBusy(true, tr("Running the test card: trims, envelope, modes, six manoeuvres…"));
    QStringList args{QStringLiteral("flighttest"), QStringLiteral("--stdin")};
    if (speed_->value() > 0) args << QStringLiteral("--speed") << QString::number(speed_->value());
    if (turbulence_->currentData().toString() != QStringLiteral("none")) args << QStringLiteral("--turbulence") << turbulence_->currentData().toString();
    proc_ = py::jsonInput(this, QStringLiteral("swarmnet.design"), args, toml_.toUtf8(), [this, req](const QJsonDocument &doc, const QString &err) {
        if (req != request_) return;
        proc_ = nullptr;
        if (doc.isNull()) {
            setBusy(false, tr("The test card failed: %1").arg(err));
            return;
        }
        stale_ = false;
        showCard(doc.object());
        if (!flown_) fly();  // the charts are never empty after a card
    });
}

QString FlightBench::lastRunTitle() const { return lastManeuver_.isEmpty() ? label_ : tr("%1 · %2").arg(label_, lastManeuver_); }

void FlightBench::showRun(const QJsonObject &run) {
    flown_ = true;
    lastRun_ = run;
    lastManeuver_ = maneuver_->currentText();
    const QJsonObject sm = run.value(QStringLiteral("summary")).toObject();
    const QJsonObject trim = run.value(QStringLiteral("trim")).toObject();
    attitude_->clear();
    attitude_->addSeries(tr("bank"), series(run, QStringLiteral("phi")), kAcid);
    attitude_->addSeries(tr("pitch"), series(run, QStringLiteral("theta")), kBone);
    attitude_->addSeries(tr("heading change"), series(run, QStringLiteral("psi")), kDim);
    aero_->clear();
    aero_->addSeries(tr("alpha"), series(run, QStringLiteral("alpha")), kBone);
    aero_->addSeries(tr("sideslip"), series(run, QStringLiteral("beta")), kCyan);
    aero_->addSeries(tr("load ×10"), series(run, QStringLiteral("nz"), 10.0), kWarn);
    energy_->clear();
    energy_->addSeries(tr("airspeed"), series(run, QStringLiteral("v")), kAcid);
    const QJsonArray alt = run.value(QStringLiteral("series")).toObject().value(QStringLiteral("alt")).toArray();
    const double h0 = alt.isEmpty() ? 0 : alt.first().toDouble();
    energy_->addSeries(tr("height change"), series(run, QStringLiteral("alt"), 1.0, -h0), kBone);
    controls_->clear();
    controls_->addSeries(tr("elevator"), series(run, QStringLiteral("elevator")), kBone);
    controls_->addSeries(tr("aileron"), series(run, QStringLiteral("aileron")), kAcid);
    controls_->addSeries(tr("rudder"), series(run, QStringLiteral("rudder")), kCyan);
    controls_->addSeries(tr("throttle ×10"), series(run, QStringLiteral("throttle"), 10.0), kWarn);
    // stall onset on the airflow chart
    const QJsonArray t = run.value(QStringLiteral("t")).toArray();
    const QJsonArray st = run.value(QStringLiteral("series")).toObject().value(QStringLiteral("stall")).toArray();
    for (int i = 0; i < st.size() && i < t.size(); ++i)
        if (st[i].toDouble() > 0.5) {
            aero_->addMarker(t[i].toDouble(), tr("STALL"), kSignal);
            break;
        }
    QString text = tr("%1: speed %2–%3 m/s · alpha max %4° · load %5…%6 g · bank max %7° · height %8 m")
                       .arg(maneuver_->currentText(), num(sm.value(QStringLiteral("min_v")).toDouble(), 1), num(sm.value(QStringLiteral("max_v")).toDouble(), 1),
                            num(sm.value(QStringLiteral("max_alpha_deg")).toDouble(), 1), num(sm.value(QStringLiteral("min_nz_g")).toDouble()),
                            num(sm.value(QStringLiteral("max_nz_g")).toDouble()), num(sm.value(QStringLiteral("max_bank_deg")).toDouble(), 0))
                       .arg(num(sm.value(QStringLiteral("alt_change_m")).toDouble(), 1));
    const QString note = trim.value(QStringLiteral("note")).toString();
    if (!note.isEmpty()) text += QStringLiteral("\n") + tr("Trim: %1").arg(note);
    for (const QJsonValue &e : run.value(QStringLiteral("events")).toArray()) text += QStringLiteral("\n") + e.toString();
    const QJsonObject to = run.value(QStringLiteral("takeoff")).toObject();
    if (!to.isEmpty())
        text += QStringLiteral("\n") + takeoffText(to);
    const QJsonObject td = run.value(QStringLiteral("touchdown")).toObject();
    if (!td.isEmpty()) {
        bool wheels = false;
        for (const QJsonValue &p : td.value(QStringLiteral("first")).toArray()) wheels |= isWheel(p.toString());
        text += QStringLiteral("\n") + (wheels ? tr("Landing: %1 m/s, sinking %2 m/s · peak %3 g · rolled %4 m%5") : tr("Belly landing: %1 m/s, sinking %2 m/s · peak %3 g · slid %4 m%5"))
                                             .arg(num(td.value(QStringLiteral("airspeed")).toDouble(), 1), num(td.value(QStringLiteral("sink_mps")).toDouble()),
                                                  num(td.value(QStringLiteral("peak_g")).toDouble(), 1), num(td.value(QStringLiteral("slide_m")).toDouble(), 1),
                                                  td.value(QStringLiteral("prop_strike")).toBool() ? tr(" · prop strike") : QString());
    }
    setBusy(false, text);
    emit finished(text.section(QLatin1Char('\n'), 0, 0));
    emit runShown();
}

void FlightBench::showCard(const QJsonObject &c) {
    const QJsonObject t = c.value(QStringLiteral("trim")).toObject(), e = c.value(QStringLiteral("envelope")).toObject();
    QString h;
    auto row = [&](const QString &k, const QString &v, const QString &cls = QString()) {
        h += QStringLiteral("<tr><th>%1</th><td class='%3'>%2</td></tr>").arg(k, v, cls);
    };
    const int worst = c.value(QStringLiteral("worst_level")).toInt();
    h += QStringLiteral("<h3>%1</h3><div class='%2'>■ %3</div>")
             .arg(tr("VERDICT"), levelClass(worst),
                  worst <= 1 ? tr("level 1 handling: every mode clearly adequate")
                  : worst == 2 ? tr("level 2: flyable, with more work for the pilot or autopilot")
                  : worst == 3 ? tr("level 3: controllable, but a mode needs attention")
                               : tr("a mode is worse than level 3: the autopilot must hold it"));
    h += QStringLiteral("<h3>%1</h3><table>").arg(tr("TRIM"));
    row(tr("Speed"), num(t.value(QStringLiteral("v")).toDouble(), 1) + tr(" m/s"));
    row(tr("Angle of attack"), num(t.value(QStringLiteral("alpha_deg")).toDouble()) + QStringLiteral("°"));
    row(tr("Elevator"), num(t.value(QStringLiteral("elevator_deg")).toDouble()) + QStringLiteral("°"),
        std::abs(t.value(QStringLiteral("elevator_deg")).toDouble()) > 10 ? QStringLiteral("warn") : QString());
    row(tr("Throttle"), num(t.value(QStringLiteral("throttle")).toDouble() * 100, 0) + QStringLiteral(" %"));
    if (!t.value(QStringLiteral("note")).toString().isEmpty()) row(tr("Note"), esc(t.value(QStringLiteral("note")).toString()), QStringLiteral("warn"));
    h += QStringLiteral("</table>");
    if (!e.value(QStringLiteral("v_min")).isNull()) {
        h += QStringLiteral("<h3>%1</h3><table>").arg(tr("LEVEL-FLIGHT ENVELOPE (TRIMMED)"));
        row(tr("Speed range"), tr("%1 – %2 m/s").arg(num(e.value(QStringLiteral("v_min")).toDouble(), 1), num(e.value(QStringLiteral("v_max")).toDouble(), 1)));
        row(tr("Stall (1 g)"), num(e.value(QStringLiteral("v_stall")).toDouble(), 1) + tr(" m/s"));
        row(tr("Best endurance"), num(e.value(QStringLiteral("v_best_endurance")).toDouble(), 1) + tr(" m/s"));
        row(tr("Best range"), tr("%1 m/s · L/D %2").arg(num(e.value(QStringLiteral("v_best_range")).toDouble(), 1), num(e.value(QStringLiteral("best_ld")).toDouble(), 1)));
        row(tr("Best climb"), tr("%1 m/s at %2 m/s").arg(num(e.value(QStringLiteral("max_climb_ms")).toDouble(), 1), num(e.value(QStringLiteral("v_best_climb")).toDouble(), 1)));
        h += QStringLiteral("</table>");
    }
    h += QStringLiteral("<h3>%1</h3><table>").arg(tr("DYNAMIC MODES"));
    const QJsonObject modes = c.value(QStringLiteral("modes")).toObject();
    const QStringList order{QStringLiteral("short_period"), QStringLiteral("phugoid"), QStringLiteral("dutch_roll"), QStringLiteral("roll"), QStringLiteral("spiral")};
    const QStringList names{tr("Short period"), tr("Phugoid"), tr("Dutch roll"), tr("Roll"), tr("Spiral")};
    for (int i = 0; i < order.size(); ++i) {
        const QJsonObject m = modes.value(order[i]).toObject();
        const bool stable = m.value(QStringLiteral("stable")).toBool();
        QString v;
        if (m.value(QStringLiteral("period_s")).isDouble())
            v = tr("period %1 s · ζ %2").arg(num(m.value(QStringLiteral("period_s")).toDouble()), num(m.value(QStringLiteral("zeta")).toDouble()));
        else v = tr("aperiodic");
        if (m.value(QStringLiteral("t_half_or_t_double")).isDouble())
            v += (stable ? tr(" · halves in %1 s") : tr(" · doubles in %1 s")).arg(num(m.value(QStringLiteral("t_half_or_t_double")).toDouble()));
        row(names[i], v, stable ? QString() : QStringLiteral("warn"));
    }
    h += QStringLiteral("</table><h3>%1</h3><table>").arg(tr("HANDLING QUALITIES · MIL-F-8785C CLASS I, CAT. B"));
    for (const QJsonValue &v : c.value(QStringLiteral("handling")).toArray()) {
        const QJsonObject q = v.toObject();
        const int lvl = q.value(QStringLiteral("level")).toInt();
        const bool rated = q.value(QStringLiteral("rated")).toBool();
        const QString val = q.value(QStringLiteral("value")).isNull() ? QStringLiteral("—") : QString::number(q.value(QStringLiteral("value")).toDouble(), 'g', 3);
        const QString lv = !rated ? tr("info") : lvl < 4 ? tr("L%1").arg(lvl) : tr("> L3");
        h += QStringLiteral("<tr title='%5'><th>%1</th><td>%2 %3</td><td class='%4'>%6</td></tr>")
                 .arg(esc(q.value(QStringLiteral("criterion")).toString()), val, esc(q.value(QStringLiteral("unit")).toString()),
                      rated ? levelClass(lvl) : QStringLiteral("dim"), esc(q.value(QStringLiteral("rule")).toString()), lv);
    }
    h += QStringLiteral("</table><h3>%1</h3><table>").arg(tr("MANOEUVRES (NONLINEAR, HANDS OFF)"));
    const QJsonObject runs = c.value(QStringLiteral("runs")).toObject();
    for (auto it = runs.begin(); it != runs.end(); ++it) {
        const QJsonObject r = it.value().toObject(), sm = r.value(QStringLiteral("summary")).toObject();
        QString v = tr("%1–%2 m/s · α ≤ %3° · %4…%5 g · Δh %6 m")
                        .arg(num(sm.value(QStringLiteral("min_v")).toDouble(), 1), num(sm.value(QStringLiteral("max_v")).toDouble(), 1),
                             num(sm.value(QStringLiteral("max_alpha_deg")).toDouble(), 0), num(sm.value(QStringLiteral("min_nz_g")).toDouble(), 1),
                             num(sm.value(QStringLiteral("max_nz_g")).toDouble(), 1), num(sm.value(QStringLiteral("alt_change_m")).toDouble(), 0));
        if (sm.contains(QStringLiteral("rms_bank_deg")))
            v += tr(" · rms bank %1° · rms load %2 g (attitude hold)").arg(num(sm.value(QStringLiteral("rms_bank_deg")).toDouble(), 1), num(sm.value(QStringLiteral("rms_nz_g")).toDouble()));
        const QJsonArray ev = r.value(QStringLiteral("events")).toArray();
        const bool ground = std::any_of(ev.begin(), ev.end(), [](const QJsonValue &x) { return x.toString().contains(QStringLiteral("ground")); });
        row(esc(it.key()), v, ground ? QStringLiteral("bad") : QString());
    }
    h += QStringLiteral("</table><h3>%1</h3><table>").arg(tr("DISCRETE GUSTS · 1 − COS, 12.5 CHORDS"));
    for (const QJsonValue &gv : c.value(QStringLiteral("gusts")).toArray()) {
        const QJsonObject g = gv.toObject();
        const bool stalled = g.value(QStringLiteral("stalled")).toBool();
        QString v = tr("%1 g simulated · %2 g Pratt (%3×) · α ≤ %4°")
                        .arg(num(g.value(QStringLiteral("n_sim_g")).toDouble()), num(g.value(QStringLiteral("n_pratt_g")).toDouble()),
                             num(g.value(QStringLiteral("ratio")).toDouble()), num(g.value(QStringLiteral("max_alpha_deg")).toDouble(), 0));
        if (stalled) v += tr(" · stalls");
        row(tr("%1 m/s at %2 m/s").arg(num(g.value(QStringLiteral("u_mps")).toDouble(), 1), num(g.value(QStringLiteral("v")).toDouble(), 1)), v,
            stalled ? QStringLiteral("warn") : QString());
    }
    h += QStringLiteral("</table><p class='dim'>%1</p>").arg(tr("Pratt's formula (the V-n gust check) assumes the aircraft only plunges; the simulation lets it pitch, "
                                                                "so a light, tailless design that weathercocks into the gust takes less load, and the stall caps a large gust."));
    const QJsonObject sp = c.value(QStringLiteral("spin")).toObject();
    if (!sp.isEmpty()) {
        h += QStringLiteral("<h3>%1</h3><table>").arg(tr("SPIN ENTRY · FULL UP AND RUDDER 4 S, THEN HANDS OFF"));
        if (!sp.value(QStringLiteral("rudder")).toBool()) row(tr("rudder"), tr("none: no yaw to start a spin"), QStringLiteral("dim"));
        row(tr("entry"), tr("%1 turns · yaw %2°/s · roll %3°/s · bank %4° · α ≤ %5°")
                             .arg(num(sp.value(QStringLiteral("turns")).toDouble()), num(sp.value(QStringLiteral("max_yaw_rate_dps")).toDouble(), 0),
                                  num(sp.value(QStringLiteral("max_roll_rate_dps")).toDouble(), 0), num(sp.value(QStringLiteral("max_bank_deg")).toDouble(), 0),
                                  num(sp.value(QStringLiteral("max_alpha_deg")).toDouble(), 0)));
        const QJsonValue rec = sp.value(QStringLiteral("recovered_s"));
        row(tr("recovery"), rec.isDouble() ? tr("flying again %1 s after release · %2 m lost").arg(num(rec.toDouble(), 1), num(sp.value(QStringLiteral("height_lost_m")).toDouble(), 0))
                                           : tr("not recovered within 10 s · %1 m lost").arg(num(sp.value(QStringLiteral("height_lost_m")).toDouble(), 0)),
            rec.isDouble() ? QString() : QStringLiteral("bad"));
        h += QStringLiteral("</table>");
    }
    const QJsonObject ds = c.value(QStringLiteral("developed_spin")).toObject();
    if (!ds.isEmpty() && ds.value(QStringLiteral("rudder")).toBool()) {
        h += QStringLiteral("<h3>%1</h3><table>").arg(tr("DEVELOPED SPIN · HELD 10 S, THEN RECOVERY"));
        if (!ds.value(QStringLiteral("spinning")).toBool()) {
            row(tr("spin"), tr("does not develop: the wing unstalls or the rotation dies"), QStringLiteral("dim"));
        } else {
            const double om = ds.value(QStringLiteral("turn_rate_dps")).toDouble();
            row(tr("spin"), tr("%1, turning %2 at %3°/s (%4 s a turn)")
                                .arg(ds.value(QStringLiteral("type")).toString(), om > 0 ? tr("right") : tr("left"), num(std::abs(om), 0),
                                     num(ds.value(QStringLiteral("seconds_per_turn")).toDouble())));
            row(tr("attitude"), tr("α %1° · sideslip %2° · pitch %3° · bank %4°")
                                    .arg(num(ds.value(QStringLiteral("alpha_deg")).toDouble(), 0), num(ds.value(QStringLiteral("beta_deg")).toDouble(), 0),
                                         num(ds.value(QStringLiteral("pitch_deg")).toDouble(), 0), num(ds.value(QStringLiteral("bank_deg")).toDouble(), 0)));
            row(tr("descent"), tr("%1 m/s, sinking %2 m/s (flat plate %3, dive %4)")
                                   .arg(num(ds.value(QStringLiteral("v")).toDouble(), 1), num(ds.value(QStringLiteral("sink_mps")).toDouble(), 1),
                                        num(ds.value(QStringLiteral("sink_flat_plate_mps")).toDouble(), 1), num(ds.value(QStringLiteral("sink_dive_mps")).toDouble(), 1)));
            const QJsonValue rec = ds.value(QStringLiteral("recovered_s"));
            row(tr("recovery"), rec.isDouble() ? tr("%1 s · %2 turns · %3 m").arg(num(rec.toDouble(), 1), num(ds.value(QStringLiteral("recovery_turns")).toDouble()),
                                                                                 num(ds.value(QStringLiteral("recovery_height_m")).toDouble(), 0))
                                               : tr("does not recover within 10 s"),
                rec.isDouble() ? QString() : QStringLiteral("bad"));
        }
        h += QStringLiteral("</table><p class='dim'>%1</p>").arg(tr("The fins stall in strips and the fuselage's cross-flow damps the rotation; a stalled tailplane's wake "
                                                                    "blankets the fin at high angles of attack, but a steep spin stays below them, so a flat spin "
                                                                    "is not predicted."));
    }
    const QJsonObject gd = c.value(QStringLiteral("ground")).toObject();
    if (!gd.isEmpty()) {
        h += QStringLiteral("<h3>%1</h3><table>").arg(tr("GROUND EFFECT · LEVEL AT %1 M/S").arg(num(gd.value(QStringLiteral("v")).toDouble(), 1)));
        const QJsonObject fr = gd.value(QStringLiteral("free")).toObject();
        row(tr("free air"), tr("α %1° · elevator %2°").arg(num(fr.value(QStringLiteral("alpha_deg")).toDouble(), 1), num(fr.value(QStringLiteral("elevator_deg")).toDouble(), 1)));
        for (const QJsonValue &tv : gd.value(QStringLiteral("trims")).toArray()) {
            const QJsonObject t = tv.toObject();
            row(tr("CG at %1 span (%2 m)").arg(num(t.value(QStringLiteral("h_over_b")).toDouble()), num(t.value(QStringLiteral("h_m")).toDouble())),
                tr("drag %1 % · α %2° · elevator %3° · throttle %4 %")
                    .arg(num(100.0 * t.value(QStringLiteral("drag_change")).toDouble(), 0), num(t.value(QStringLiteral("alpha_deg")).toDouble(), 1),
                         num(t.value(QStringLiteral("elevator_deg")).toDouble(), 1), num(100.0 * t.value(QStringLiteral("throttle")).toDouble(), 0)));
        }
        const QJsonObject gl = gd.value(QStringLiteral("glide")).toObject();
        const QJsonObject g = gl.value(QStringLiteral("ground")).toObject(), f = gl.value(QStringLiteral("free")).toObject();
        const bool noseDrops = g.value(QStringLiteral("theta_deg")).toDouble() < f.value(QStringLiteral("theta_deg")).toDouble() - 1.0;
        row(tr("hands-off glide from %1 m").arg(num(gd.value(QStringLiteral("glide_from_m")).toDouble(), 0)),
            tr("touchdown sink %1 m/s (free air %2) · pitch %3° (%4°)%5")
                .arg(num(g.value(QStringLiteral("sink_mps")).toDouble()), num(f.value(QStringLiteral("sink_mps")).toDouble()),
                     num(g.value(QStringLiteral("theta_deg")).toDouble(), 1), num(f.value(QStringLiteral("theta_deg")).toDouble(), 1),
                     noseDrops ? tr(" · nose drops: hold the flare") : QString()),
            noseDrops ? QStringLiteral("warn") : QString());
        const QJsonObject td = g.value(QStringLiteral("touchdown")).toObject();
        const bool wheels = gd.value(QStringLiteral("wheels")).toBool();
        if (!td.isEmpty()) {
            QStringList first;
            for (const QJsonValue &p : td.value(QStringLiteral("first")).toArray()) first << p.toString();
            const bool strike = td.value(QStringLiteral("prop_strike")).toBool();
            row(wheels ? tr("hands-off touchdown") : tr("belly landing"),
                (wheels ? tr("on the %1 · peak %2 g · rolls %3 m unbraked · heading %4°%5") : tr("on the %1 · peak %2 g · slides %3 m on grass · heading %4°%5"))
                                         .arg(first.join(tr(" and ")), num(td.value(QStringLiteral("peak_g")).toDouble(), 1),
                                              num(td.value(QStringLiteral("slide_m")).toDouble(), 0), num(td.value(QStringLiteral("heading_change_deg")).toDouble(), 0),
                                              strike ? tr(" · the prop strikes: fold it or carry spares") : QString()),
                strike ? QStringLiteral("warn") : QString());
        }
        h += QStringLiteral("</table><p class='dim'>%1</p>").arg(tr("From the vortex lattice with its image in the ground (Wieselsberger's induced-drag factor, checked). Elevator negative is trailing edge up. "
                                                                    "The airframe meets the ground at the outermost points of its 3D model, each a spring with sliding friction; the prop disc's rim only reports a strike.")
                                                                     + (wheels ? QString() : tr(" No landing gear: add [[gear]] to the revision to roll on wheels.")));
    }
    const QJsonObject rw = c.value(QStringLiteral("runway")).toObject();
    if (!rw.isEmpty()) {
        h += QStringLiteral("<h3>%1</h3><table>").arg(tr("RUNWAY · ON THE LANDING GEAR"));
        const QJsonObject to = rw.value(QStringLiteral("takeoff")).toObject();
        if (!to.isEmpty()) {
            row(tr("speeds"), tr("stall %1 · rotate %2 · climb-out %3 m/s")
                                  .arg(num(to.value(QStringLiteral("v_stall")).toDouble(), 1), num(to.value(QStringLiteral("v_r")).toDouble(), 1),
                                       num(to.value(QStringLiteral("v2")).toDouble(), 1)));
            const bool cleared = to.value(QStringLiteral("cleared")).toBool();
            const bool strike = to.value(QStringLiteral("tail_strike")).toBool() || to.value(QStringLiteral("prop_strike")).toBool();
            row(tr("take-off"), takeoffText(to), !cleared || strike ? QStringLiteral("bad") : QString());
        }
        const QJsonObject ld = rw.value(QStringLiteral("landing")).toObject();
        if (!ld.isEmpty()) {
            QStringList first;
            for (const QJsonValue &p : ld.value(QStringLiteral("first")).toArray()) first << p.toString();
            const bool strike = ld.value(QStringLiteral("prop_strike")).toBool();
            const double g = ld.value(QStringLiteral("peak_g")).toDouble();
            row(tr("landing"), tr("flared onto the %1 at %2 m/s, sinking %3 m/s · peak %4 g · braked to a stop in %5 m%6")
                                   .arg(first.join(tr(" and ")), num(ld.value(QStringLiteral("airspeed")).toDouble(), 1), num(ld.value(QStringLiteral("sink_mps")).toDouble()),
                                        num(g, 1), num(ld.value(QStringLiteral("slide_m")).toDouble(), 0), strike ? tr(" · the prop strikes") : QString()),
                strike || g > 3.0 ? QStringLiteral("warn") : QString());
        }
        row(tr("tail strike"), tr("at %1° nose-up on the main wheels").arg(num(rw.value(QStringLiteral("tail_clearance_deg")).toDouble(), 0)));
        h += QStringLiteral("</table><p class='dim'>%1</p>").arg(tr("Each wheel is a spring and damper carrying its share of the weight; it rolls against rolling friction (%1 on grass), "
                                                                    "brakes on the braked wheels (%2), and its tyre's side force grows with the slip angle. "
                                                                    "The take-off and landing pilots hold the nose down to rotation, then the climb attitude; "
                                                                    "the landing flares onto the main wheels.")
                                                                     .arg(num(rw.value(QStringLiteral("rolling")).toDouble()), num(rw.value(QStringLiteral("braked")).toDouble())));
    }
    const QJsonObject pw = c.value(QStringLiteral("power")).toObject();
    if (!pw.isEmpty()) {
        QStringList props;
        for (const QJsonValue &pv : pw.value(QStringLiteral("props")).toArray()) {
            const QJsonObject p = pv.toObject();
            const double y = p.value(QStringLiteral("y_m")).toDouble();
            props << tr("%1 turning %2%3")
                         .arg(p.value(QStringLiteral("pusher")).toBool() ? tr("pusher") : tr("tractor"), p.value(QStringLiteral("turns")).toString(),
                              y != 0.0 ? tr(" at y %1 m").arg(num(y)) : QString());
        }
        h += QStringLiteral("<h3>%1</h3><table>").arg(tr("POWER EFFECTS · AGAINST POWER OFF"));
        row(tr("props (%1 mm)").arg(num(1000.0 * pw.value(QStringLiteral("diameter_m")).toDouble(), 0)), props.join(QStringLiteral(" · ")));
        const bool asym = pw.value(QStringLiteral("asymmetric")).toBool();
        for (const auto &[key, label] : {std::pair{QStringLiteral("cruise"), tr("cruise")}, std::pair{QStringLiteral("climb"), tr("full power")}}) {
            const QJsonObject r = pw.value(key).toObject();
            QString txt = tr("jet +%1 m/s · swirl %2 m/s").arg(num(r.value(QStringLiteral("jet_mps")).toDouble(), 1), num(r.value(QStringLiteral("swirl_mps")).toDouble(), 1));
            if (key == QStringLiteral("climb"))
                txt += tr(" · climb %1° (%2°)").arg(num(r.value(QStringLiteral("gamma_deg")).toDouble(), 1), num(r.value(QStringLiteral("gamma_off_deg")).toDouble(), 1));
            txt += tr(" · α %1° (%2°) · elevator %3° (%4°)")
                       .arg(num(r.value(QStringLiteral("alpha_deg")).toDouble(), 1), num(r.value(QStringLiteral("alpha_off_deg")).toDouble(), 1),
                            num(r.value(QStringLiteral("elevator_deg")).toDouble(), 1), num(r.value(QStringLiteral("elevator_off_deg")).toDouble(), 1));
            if (asym) {
                txt += tr(" · aileron %1° · rudder %2° · bank %3°")
                           .arg(num(r.value(QStringLiteral("aileron_deg")).toDouble(), 1), num(r.value(QStringLiteral("rudder_deg")).toDouble(), 1),
                                num(r.value(QStringLiteral("bank_deg")).toDouble(), 1));
                if (r.value(QStringLiteral("beta_deg")).toDouble() != 0.0) txt += tr(" · sideslip %1°").arg(num(r.value(QStringLiteral("beta_deg")).toDouble(), 1));
            }
            const QString note = r.value(QStringLiteral("note")).toString();
            if (!note.isEmpty()) txt += QStringLiteral(" · ") + note;
            row(label, txt, note.isEmpty() ? QString() : QStringLiteral("warn"));
        }
        const QJsonValue gain = pw.value(QStringLiteral("elevator_gain"));
        if (gain.isDouble()) row(tr("elevator at full throttle"), tr("%1× its power at idle").arg(num(gain.toDouble())));
        h += QStringLiteral("</table><p class='dim'>%1</p>").arg(tr("Actuator-disc slipstream (jet and swirl) on the vortex lattice, torque reaction and thrust line; in brackets the same aircraft with power effects off. Rudder negative yaws the nose right. Trimmed against the props at cruise, a single-prop aircraft drops a wing when the power comes off at the stall."));
    }
    h += QStringLiteral("<p class='dim'>%1</p>").arg(tr("Modes from the nonlinear model linearised about trim. The specification is written for piloted aircraft; an autopilot tolerates a mildly unstable spiral, and the control-anticipation parameter always reads high on a small airframe (frequencies grow as 1/√size)."));
    card_->setHtml(h);
    const QString line = tr("%1: handling level %2 · trims at %3 m/s · envelope %4–%5 m/s")
                             .arg(label_, worst < 4 ? QString::number(worst) : tr(">3"), num(t.value(QStringLiteral("v")).toDouble(), 1),
                                  num(e.value(QStringLiteral("v_min")).toDouble(), 1), num(e.value(QStringLiteral("v_max")).toDouble(), 1));
    setBusy(false, line);
    emit finished(line);
}
