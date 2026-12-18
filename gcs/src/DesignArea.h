#pragma once
// DESIGN: your drone models (designs, one file per revision) and units (physical aircraft with a
// logbook), their aerodynamics, mission-driven synthesis and their history. Everything is computed
// by `python -m swarmnet.design` (the same code the simulator and tests use); files live in fleet/.

#include <QByteArray>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonObject>
#include <QStringList>
#include <QTimer>
#include <QWidget>

#include <functional>

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QProcess;
class QProgressBar;
class QPushButton;
class QSpinBox;
class QTabWidget;
class QTableWidget;
class QTextBrowser;
class ChartView;
class CadStudio;
class AirfoilBench;
class BalanceBench;
class ElectronicsBench;
class PlanformView;
class Plate;
class TimelineView;

class DesignArea : public QWidget {
    Q_OBJECT
public:
    explicit DesignArea(QWidget *parent = nullptr);
    ~DesignArea() override;
    void refresh();  // re-read fleet/
    // Pages, numbered as before the stages existed (console `area`, --design-tab)
    enum Page { kModels, kUnits, kAero, kHistory, kSynth, kCad, kBalance, kElectronics, kAirfoils, kFlight, kPageCount };
    void showTab(int page);
    void analyseModel(const QString &codename, int revision = 0);
    void runSynthArgs(const QString &cliArgs);
    int modelCount() const;
    int unitCount() const;
    // DESIGN → 3D · CAD on a fleet model (the `--cad CODE` start option and "open in 3D").
    void openCad(const QString &codename, int revision = 0);
    // SHAPE · 3D with landing gear laid out on `codename` (tricycle, taildragger, none)
    void layoutGear(const QString &codename, const QString &kind, int revision = 0);
    // SHAPE · 3D with the configuration changed (`configure` arguments)
    void configure(const QString &codename, const QStringList &args, int revision = 0);
    void openBalance(const QString &codename);
    void openAirfoil(const QString &path, double scale = 0, const QString &outDir = QString());  // Design → Airfoils, a .dat file to split for SolidWorks
    void openElectronics(const QString &codename);
    // AIRCRAFT workbench: make `codename` the aircraft on the bench (keeps unsaved edits when it
    // already is), then fly it: `maneuver` empty runs the whole test card.
    bool selectAircraft(const QString &codename, int revision = 0);  // true: loading it now
    void flightTest(const QString &codename, const QString &maneuver = QString(), const QString &turbulence = QString(), int revision = 0);
    // Replay the bench's last flown manoeuvre on the 3D model (SHAPE · 3D); false: none flown yet.
    bool replayLastFlight();  // a run still being flown is replayed when it lands

signals:
    void editFile(const QString &path);  // open a fleet file in the code editor
    void fleetChanged(int models, int units);
    void flightFinished(const QString &summary);  // a flight-test run ended (for the console)

private:
    QWidget *buildModels();
    QWidget *buildUnits();
    QWidget *buildAero();
    QWidget *buildHistory();
    QWidget *buildSynth();
    QWidget *buildCraftBar();
    void aircraftChanged();
    void fillCraftRevisions(const QString &codename, int revision);
    void runPendingFlight();
    void showModel(const QString &codename, int revision = 0);
    void showUnit(const QString &tail);
    void showHistory(const QString &codename);
    void runAnalysis();
    void fillAeroRevisions(const QString &codename);
    void runSynth();
    // Fill the mission form from the aircraft on the bench: its [mission] (or, without one, the
    // figures it flies today) and the synthesis family its layout matches.
    void synthFromBench();
    // `code` (a fleet model) or else `toml` (sent on stdin); `quiet` only fills the form;
    // `then` runs once the form is filled (or there was nothing to fill)
    void readBenchMission(const QString &code, const QString &toml, const QString &name, bool fromDesign, bool quiet,
                          std::function<void()> then = {});
    // Set the mission form to the flags of a synth command line (`--like` is left to the caller)
    void syncSynthForm(const QStringList &args);
    // The aircraft on the bench as FROM BENCH names it: code and revision, or the unsaved label
    QString benchIdentity() const;
    // Show (or drop, with an empty name) the bench mission the next SYNTHESIZE carries
    void setBenchMission(const QString &toml, const QString &of);
    QString benchMission_;    // revision text with the [mission] FROM BENCH took; passed as --mission
    QString benchMissionOf_;  // whose it is: a different aircraft on the bench drops it
    void startSynthProcess(const QStringList &args, const QString &label);
    void stopSynth();
    void updateSynthElapsed();
    void handleSynthStderr();
    void showSynthResults(const QJsonObject &root);
    void showSynthDetail(int row);
    void writeSynthesized();
    void newModel();
    void newRevision();
    void newUnit();
    void addLogEntry();
    QString fleetDir() const;
    QJsonObject unitJson(const QString &tail) const;

    QJsonObject list_;  // `list --json`
    QJsonObject shownModel_;
    QTabWidget *tabs_;           // the four stages
    QList<QTabWidget *> stages_;  // each stage's pages
    struct Where { int stage = 0, index = 0; };
    QList<Where> pages_;          // Page -> stage and tab
    CadStudio *cad_ = nullptr;
    BalanceBench *balance_ = nullptr;
    ElectronicsBench *electronics_ = nullptr;
    AirfoilBench *airfoils_ = nullptr;
    class FlightBench *flight_ = nullptr;
    // the AIRCRAFT bar: the one aircraft every workbench step works on
    QComboBox *craftModel_ = nullptr, *craftRev_ = nullptr;
    QLabel *craftState_ = nullptr;
    bool aeroStale_ = true;
    int aeroRequest_ = 0;
    QString pendingFlightCode_, pendingManeuver_;
    bool pendingFlight_ = false;
    bool replayQueued_ = false;  // console `replay` while a run is still flying
    QPushButton *synthCadBtn_ = nullptr;
    // models
    QListWidget *models_;
    QComboBox *modelRev_;
    QLabel *modelHead_;
    PlanformView *planform_;
    QTextBrowser *modelInfo_;
    // units
    QListWidget *units_;
    QLabel *unitHead_;
    TimelineView *logbook_;
    // aero
    QComboBox *aeroModel_, *aeroRev_;
    QDoubleSpinBox *aeroAlt_;
    QPushButton *analyseBtn_;
    QLabel *aeroStatus_;
    PlanformView *aeroPlan_;
    QTextBrowser *aeroNumbers_;
    ChartView *powerChart_, *ldChart_, *liftChart_, *spanChart_;
    // history
    QComboBox *historyModel_;
    TimelineView *history_;
    int historyRequest_ = 0;
    // synthesize
    QComboBox *synthFamily_ = nullptr;
    QComboBox *synthObjective_ = nullptr;
    QComboBox *synthMaterial_ = nullptr;
    QDoubleSpinBox *synthPayload_ = nullptr;
    QDoubleSpinBox *synthEndurance_ = nullptr;
    QDoubleSpinBox *synthRange_ = nullptr;
    QDoubleSpinBox *synthStall_ = nullptr;
    QDoubleSpinBox *synthCruise_ = nullptr;
    QDoubleSpinBox *synthMinSpan_ = nullptr;
    QDoubleSpinBox *synthMaxSpan_ = nullptr;
    QDoubleSpinBox *synthMaxMass_ = nullptr;
    QDoubleSpinBox *synthAlt_ = nullptr;
    QSpinBox *synthStarts_ = nullptr;
    QPushButton *synthRunBtn_ = nullptr;
    QPushButton *synthBenchBtn_ = nullptr;
    QPushButton *synthStopBtn_ = nullptr;
    QProgressBar *synthProgress_ = nullptr;
    QLabel *synthMeta_ = nullptr;
    QLabel *synthStatus_ = nullptr;
    Plate *synthPlate_ = nullptr;
    QLabel *synthHead_ = nullptr;
    QLineEdit *synthCode_ = nullptr;
    QPushButton *synthWriteBtn_ = nullptr;
    QPushButton *synthAeroBtn_ = nullptr;
    QTableWidget *synthRank_ = nullptr;
    PlanformView *synthPlan_ = nullptr;
    QTextBrowser *synthInfo_ = nullptr;
    QProcess *synthProc_ = nullptr;
    QByteArray synthOutBuf_;
    QByteArray synthErrBuf_;
    QStringList synthErrTail_;
    QElapsedTimer synthClock_;
    QTimer synthTick_;
    int synthTotalTicks_ = 0;
    int synthDoneTicks_ = 0;
    int synthFamiliesTotal_ = 0;
    int synthFamiliesDone_ = 0;
    QJsonArray synthRanking_;
    QString synthWrittenCode_;
    int synthWrittenRev_ = 0;
};
