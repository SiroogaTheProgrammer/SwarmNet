#pragma once
#include <QJsonObject>
#include <QMainWindow>
#include <QPointF>
#include <QTimer>

#include "ApiClient.h"
#include "BackendProcess.h"

class MapView;
class QTableWidget;
class QListWidget;
class QComboBox;
class QDoubleSpinBox;
class QAction;
class QPlainTextEdit;
class QPushButton;
class QLabel;
class ReleasePanel;
class CodeEditor;
class SelfUpdatePanel;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    MainWindow();
    // Scripting / docs: connect, log in with a demo account, show a tab, save a screenshot.
    void autoDemoLogin(const QUrl &server, const QString &demoFile, const QString &role);
    void showTab(int index);
    void screenshotLater(const QString &file, int afterMs);
    void setTruthView(bool on);

protected:
    void closeEvent(QCloseEvent *e) override;

private:
    QWidget *buildOperations();
    void buildToolbar();
    void startBackend();
    void showLogin();
    void poll();
    void applyState(const QJsonObject &st);
    void updateFleet(const QJsonObject &frame, const QJsonArray &fleet);
    void sendCommand(const QString &cmd);
    void decideSelectedTask(bool approve);
    void updateControls();

    ApiClient api_;
    BackendProcess backend_;
    QTimer poll_;
    bool inFlight_ = false;
    int next_ = 0;
    int selected_ = -1;
    QPointF picked_;
    bool havePicked_ = false;

    MapView *map_ = nullptr;
    QTableWidget *fleet_ = nullptr;
    QListWidget *tasks_ = nullptr, *events_ = nullptr, *audit_ = nullptr;
    QComboBox *scenario_ = nullptr;
    QDoubleSpinBox *speed_ = nullptr;
    QAction *truthAct_ = nullptr, *pauseAct_ = nullptr, *loginAct_ = nullptr, *logoutAct_ = nullptr;
    QPushButton *rtbBtn_, *resumeBtn_, *investigateBtn_, *lostBtn_, *approveBtn_, *rejectBtn_;
    QLabel *selLabel_ = nullptr, *cmdMsg_ = nullptr, *statusLabel_ = nullptr;
    QPlainTextEdit *backendLog_ = nullptr;
    ReleasePanel *releases_ = nullptr;
    CodeEditor *code_ = nullptr;
    SelfUpdatePanel *selfUpdate_ = nullptr;
};
