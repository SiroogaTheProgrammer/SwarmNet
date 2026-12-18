#pragma once
// DESIGN → AIRCRAFT → FLIGHT TEST: the aircraft on screen (the 3-D model with its edits, or a
// saved revision) flown in the six-degree-of-freedom simulation of `python -m swarmnet.design
// fly / flighttest` (design/sixdof.py). The card gives the trim, the level-flight envelope, the
// dynamic modes rated against MIL-F-8785C and the standard manoeuvres; "Fly" runs one manoeuvre
// and plots its time history.

#include <QJsonObject>
#include <QWidget>

class ChartView;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTextBrowser;

class FlightBench : public QWidget {
    Q_OBJECT
public:
    explicit FlightBench(QWidget *parent = nullptr);
    // What to fly: the model's revision-file text (edited or not) and a name for it.
    void setAircraft(const QString &toml, const QString &label);
    bool hasAircraft() const { return !toml_.isEmpty(); }
    bool stale() const { return stale_; }
    void runCard();
    void fly();
    // console: `fly CODE maneuver` lands here with the manoeuvre preset
    void setManeuver(const QString &name);
    void setTurbulence(const QString &level);
    // the last run flown, for a 3D replay (empty until one is flown for this aircraft)
    QJsonObject lastRun() const { return flown_ ? lastRun_ : QJsonObject(); }
    QString lastRunTitle() const;
    bool flying() const { return proc_ != nullptr; }  // a run or the card is in progress

signals:
    void finished(const QString &summary);  // one line, for the console
    void replayRequested(const QJsonObject &run, const QString &title);  // "Watch in 3D"
    void runShown();  // a manoeuvre's time history is on the charts

private:
    QStringList flyArgs() const;
    void showCard(const QJsonObject &card);
    void showRun(const QJsonObject &run);
    void setBusy(bool on, const QString &text);

    QString toml_, label_;
    bool stale_ = true;
    bool flown_ = false;  // a time history is on the charts for this aircraft
    int request_ = 0;
    QObject *proc_ = nullptr;

    QLabel *head_;
    QComboBox *maneuver_, *turbulence_;
    QDoubleSpinBox *speed_, *duration_, *flap_;
    QSpinBox *seed_;
    QCheckBox *autopilot_;
    QPushButton *flyBtn_, *cardBtn_, *replayBtn_;
    QJsonObject lastRun_;
    QString lastManeuver_;
    QLabel *status_;
    QTextBrowser *card_;
    ChartView *attitude_, *aero_, *energy_, *controls_;
};
