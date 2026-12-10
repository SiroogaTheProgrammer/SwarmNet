#pragma once
// The window's chrome in the operations-console look: the icon rail on the left that switches
// areas, the chip bar along the top, and the floating glass cards over the operations map (the
// mission card and the assistant panel).

#include "Theme.h"

#include <QList>
#include <QPair>
#include <QWidget>

// ---------------------------------------------------------------- icon rail
class IconRail : public QWidget {
    Q_OBJECT
public:
    explicit IconRail(QWidget *parent = nullptr);
    // Area buttons from the top (below the logo); tools from the bottom up.
    void addArea(theme::Icon icon, const QString &tip);
    void addTool(theme::Icon icon, const QString &tip);
    void setCurrent(int area);
    QRect toolRect(int tool) const;  // for popping a menu up beside a tool
    QSize sizeHint() const override { return {64, 480}; }
    QSize minimumSizeHint() const override { return {64, 200}; }

signals:
    void areaChosen(int area);
    void toolClicked(int tool);

protected:
    void paintEvent(QPaintEvent *) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void mousePressEvent(QMouseEvent *e) override;
    void leaveEvent(QEvent *) override {
        hover_ = -1;
        update();
    }
    bool event(QEvent *e) override;  // tooltips

private:
    QRect areaRect(int i) const;
    int hit(const QPoint &pos) const;  // 0.. areas, 1000+ tools, -1 nothing
    QList<QPair<theme::Icon, QString>> areas_, tools_;
    int current_ = 0, hover_ = -1;
};

// ---------------------------------------------------------------- chips along the top
class ChipBar : public QWidget {
    Q_OBJECT
public:
    explicit ChipBar(QWidget *parent = nullptr);
    void setTitle(const QString &title) {
        title_ = title;
        update();
    }
    // chips: label, value, value colour
    void setChips(const QList<std::tuple<QString, QString, QColor>> &chips) {
        chips_ = chips;
        update();
    }
    QSize sizeHint() const override { return {600, 52}; }
    QSize minimumSizeHint() const override { return {120, 52}; }

protected:
    void paintEvent(QPaintEvent *) override;

private:
    QString title_;
    QList<std::tuple<QString, QString, QColor>> chips_;
};

// ---------------------------------------------------------------- mission card
// "OP: NAME" with a phase tag and label/value rows, floating over the map's top-left corner.
class MissionCard : public QWidget {
    Q_OBJECT
public:
    explicit MissionCard(QWidget *parent = nullptr);
    void setMission(const QString &name, const QString &phase, const QColor &phaseColor);
    void setRows(const QList<std::tuple<QString, QString, QColor>> &rows);
    QSize sizeHint() const override;

protected:
    void paintEvent(QPaintEvent *) override;

private:
    QString name_, phase_;
    QColor phaseColor_;
    QList<std::tuple<QString, QString, QColor>> rows_;
};

// ---------------------------------------------------------------- assistant
// The mint panel: the local model's state, the mission brief and the latest insights (the events
// worth reading). Clicking it opens the console, where the assistant is asked.
class AssistantPanel : public QWidget {
    Q_OBJECT
public:
    explicit AssistantPanel(QWidget *parent = nullptr);
    void setAgent(const QString &state, bool on);
    void setBrief(const QString &brief);
    // insights: time text, line, colour
    void setInsights(const QList<std::tuple<QString, QString, QColor>> &items);
    QSize sizeHint() const override;
    bool hasHeightForWidth() const override { return true; }
    int heightForWidth(int w) const override;

signals:
    void openRequested();

protected:
    void paintEvent(QPaintEvent *) override;
    void mousePressEvent(QMouseEvent *) override { emit openRequested(); }
    void enterEvent(QEnterEvent *) override {
        hover_ = true;
        update();
    }
    void leaveEvent(QEvent *) override {
        hover_ = false;
        update();
    }

private:
    QString agent_, brief_;
    bool agentOn_ = false, hover_ = false;
    QList<std::tuple<QString, QString, QColor>> insights_;
};
