#pragma once
#include <QJsonObject>
#include <QMainWindow>
#include <QPointF>
#include <QHash>
#include <QPointer>
#include <QSet>
#include <QJsonArray>
#include <functional>
#include <QTimer>

#include "ApiClient.h"
#include "BackendProcess.h"
#include "Theme.h"

class MapView;
class QTableWidget;
class QListWidget;
class QComboBox;
class QDoubleSpinBox;
class QSpinBox;
class QAction;
class QPlainTextEdit;
class QPushButton;
class QLabel;
class ReleasePanel;
class CodeEditor;
class SelfUpdatePanel;
class Plate;
class HomeView;
class SimulatorArea;
class FieldArea;
class LaunchArea;
class CodeMapArea;
class QTabWidget;
class DesignArea;
class LiquidBackdrop;
class QDialog;
class Terminal;
class Agent;
class ModelServer;
class QTabBar;
class QStackedWidget;
class QSplitter;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    MainWindow();
    // Scripting / docs: connect, log in with a demo account, show a tab, save a screenshot.
    void autoDemoLogin(const QUrl &server, const QString &demoFile, const QString &role);
    void showTab(int index);  // 0 home, 1 design, 2 code, 3 simulate & test, 4 operations, 5 field
    void analyse(const QString &codename);  // Design → Aerodynamics for this model
    void synthesize(const QString &cliArgs);  // Design → Synthesize with CLI args
    void openCad(const QString &codename);    // Design → 3D · CAD for this model
    void openAirfoil(const QString &path);    // Design → Airfoils with this .dat file
    void showDesignTab(int index);           // a DesignArea::Page
    void showOps(int page);                  // 0 launch, 1 map, 2 rollout, 3 log
    void setReducedMotion(bool on, bool persist = true);
    QString layoutReport() const;            // minimum sizes of the strip and every area (sizing diagnostics)
    // Runs one terminal command line (`;` separates several); `done` gets its output text.
    void runCommand(const QString &line, bool fromAgent, std::function<void(QString)> done);
    void runStartup(const QString &commands, const QUrl &agentUrl, const QString &agentModel, const QString &ask,
                    const QString &type = QString());
    void screenshotLater(const QString &file, int afterMs);
    void setTruthView(bool on);
    void selectDrones(const QSet<int> &ids);
    void setImagery(const QString &name);  // "none", "sim" or "satellite"

protected:
    void closeEvent(QCloseEvent *e) override;

private:
    QWidget *buildOperations();
    void buildToolbar();
    void startBackend(const QString &scenario, double speed);
    void showLogin();
    void poll();
    void applyState(const QJsonObject &st);
    void updateFleet(const QJsonObject &frame, const QJsonArray &fleet);
    void sendCommand(const QString &cmd, const QJsonObject &args = {}, bool withPoint = false);
    void setSelection(const QSet<int> &ids, bool fromFleet);
    void fetchTerrain();
    void askSatelliteLocation();
    void setupTerminal();
    void setUiMode(bool terminal);
    void bootConsole();
    void refreshAgentLabel();
    void askAgent(const QString &text);
    void startModel(bool quiet);
    void onTerminalLine(const QString &line);
    void onToolCall(const QString &id, const QString &name, const QJsonObject &args);
    void nextConfirm();
    void commandDrones(const QString &cmd, const QList<int> &ids, const QPointF *point, const QJsonObject &args,
                       std::function<void(QString)> done);
    void decideSelectedTask(bool approve);
    void updateControls();

    ApiClient api_;
    BackendProcess backend_;
    QTimer poll_;
    bool inFlight_ = false;
    int next_ = 0;
    QSet<int> sel_;
    QHash<int, QString> droneModel_;  // node -> fleet model code name (or unit tail) from the scenario
    bool terrainFetched_ = false;
    QPointF picked_;
    bool havePicked_ = false;

    MapView *map_ = nullptr;
    QTableWidget *fleet_ = nullptr;
    QListWidget *tasks_ = nullptr, *events_ = nullptr, *audit_ = nullptr;
    QAction *truthAct_ = nullptr, *pauseAct_ = nullptr, *loginAct_ = nullptr, *logoutAct_ = nullptr;
    QAction *sweepAct_ = nullptr, *reduceMotionAct_ = nullptr;
    QString scenarioName_;
    QTabBar *modes_ = nullptr;
    QStackedWidget *stack_ = nullptr;
    theme::DisplayLabel *clock_ = nullptr;
    QLabel *link_ = nullptr;
    QAction *operatorAct_ = nullptr;
    Plate *fleetPlate_ = nullptr, *taskPlate_ = nullptr, *cmdPlate_ = nullptr;
    QPushButton *rtbBtn_, *resumeBtn_, *investigateBtn_, *lostBtn_, *approveBtn_, *rejectBtn_;
    QPushButton *gotoBtn_, *holdBtn_, *flightBtn_;
    QDoubleSpinBox *pointX_, *pointY_;
    QSpinBox *altBox_, *speedBox_, *radiusBox_, *durationBox_;
    QLabel *cmdMsg_ = nullptr, *statusLabel_ = nullptr;
    QPlainTextEdit *backendLog_ = nullptr;
    ReleasePanel *releases_ = nullptr;
    CodeEditor *code_ = nullptr;
    SelfUpdatePanel *selfUpdate_ = nullptr;
    HomeView *home_ = nullptr;
    SimulatorArea *simulator_ = nullptr;
    FieldArea *field_ = nullptr;
    LaunchArea *launch_ = nullptr;
    CodeMapArea *codeArea_ = nullptr;
    QTabWidget *ops_ = nullptr;
    DesignArea *design_ = nullptr;
    QDialog *updateDialog_ = nullptr;
    Terminal *terminal_ = nullptr;
    QWidget *areas_ = nullptr;
    QWidget *strip_ = nullptr;
    LiquidBackdrop *backdrop_ = nullptr;
    class IconRail *rail_ = nullptr;
    class ChipBar *chips_ = nullptr;
    class MissionCard *mission_ = nullptr;
    class AssistantPanel *assistant_ = nullptr;
    QMenu *menu_ = nullptr;
    void updateOverlay();  // mission card, assistant, chips and the map's timeline from lastState_
    QPointer<MapView> liveMap_;          // the console's live map block (the newest one)
    QPointer<class FleetTable> liveTable_;  // `watch status`
    QJsonObject lastMeta_, lastStatic_;
    bool blockShown_ = false;  // the last command answered with a visual block (no need to print its text too)
    bool uiTerminal_ = true;
    QWidget *termButtons_ = nullptr;  // window buttons in the console header (frameless only)
    Agent *agent_ = nullptr;
    ModelServer *server_ = nullptr;
    QString pendingAsk_;  // a question that waits for the model server to come up
    QJsonObject lastFrame_, lastState_;
    QJsonArray lastTasks_;
    qsizetype eventsPrinted_ = 0;
    QProcess *termProc_ = nullptr;
    bool autoApprove_ = false;
    bool quittingForScreenshot_ = false;
    struct Confirm { QString command; std::function<void(bool)> answer; };
    QList<Confirm> confirms_;  // agent actions waiting for the operator, one at a time
};
