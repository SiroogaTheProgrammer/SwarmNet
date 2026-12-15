#pragma once
// The electronics bench: interactive wiring schematic, power-rail budget, FC pinout,
// 3D-routed AWG wire harness table, BOM, ERC checks, and one-click export (SVG schematic,
// KiCad .net netlist, CSV BOM, ArduPilot .param, JSON) powered by `swarmnet.design.electronics`.

#include <QJsonObject>
#include <QStringList>
#include <QWidget>

class QComboBox;
class QLabel;
class QPushButton;
class QTableWidget;
class QTextBrowser;
class SchematicView;

class ElectronicsBench : public QWidget {
    Q_OBJECT
public:
    explicit ElectronicsBench(QWidget *parent = nullptr);
    void setModels(const QStringList &codes);
    void open(const QString &code);

signals:
    void actionTriggered(const QString &code, const QJsonObject &action);
    void pinsChanged(const QString &code, const QString &pinsFile);
    void openCodeFile(const QString &path);

private:
    void load();
    void applyDesign(const QJsonObject &doc);
    void exportPackage();
    void triggerAction(const QString &actionKey, bool openCadAfter = false);
    void editSelectedPin();
    void resetPins();
    QString generatedDir() const;
    QString pinsFilePath() const;

    QComboBox *model_ = nullptr;
    QComboBox *autopilot_ = nullptr;
    QComboBox *redundancy_ = nullptr;
    QPushButton *refreshBtn_ = nullptr;
    QPushButton *exportBtn_ = nullptr;
    QPushButton *reassignBtn_ = nullptr;
    QPushButton *resetPinsBtn_ = nullptr;
    QPushButton *openHeaderBtn_ = nullptr;
    QComboBox *actionBox_ = nullptr;
    QPushButton *watchCadBtn_ = nullptr;
    QLabel *actionReadout_ = nullptr;
    QLabel *status_ = nullptr;
    SchematicView *schematic_ = nullptr;
    QTextBrowser *overview_ = nullptr;
    QTableWidget *railsTable_ = nullptr;
    QTableWidget *pinoutTable_ = nullptr;
    QTableWidget *wiresTable_ = nullptr;
    QTableWidget *bomTable_ = nullptr;
    QJsonObject actions_;
    QString code_;
    int request_ = 0;
};
