#pragma once
// The window's chrome in the minimalist liquid-glass look: the floating rounded glass icon rail
// on the left with smooth active-indicator motion, the airy pill chip bar along the top, and
// the floating glass cards over the operations map (mission card and assistant panel).

#include "Theme.h"

#include <QList>
#include <QPair>
#include <QTimer>
#include <QWidget>

// ---------------------------------------------------------------- icon rail
class IconRail : public QWidget {
    Q_OBJECT
public:
    explicit IconRail(QWidget *parent = nullptr);
    // Area buttons from the top (below the logo); tools from the bottom up.
    void addArea(theme::Icon icon, const QString &tip);
    void addTool(theme::Icon icon, const QString &tip);
    void setCurrent(int area);  // -1: none (Home)
    void setLogoTip(const QString &tip) { logoTip_ = tip; }
    QRect toolRect(int tool) const;  // for popping a menu up beside a tool
    QSize sizeHint() const override { return {70, 480}; }
    QSize minimumSizeHint() const override { return {70, 200}; }

signals:
    void areaChosen(int area);
    void toolClicked(int tool);
    void homeClicked();  // the logo

protected:
    void paintEvent(QPaintEvent *) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void mousePressEvent(QMouseEvent *e) override;
    void leaveEvent(QEvent *) override;
    bool event(QEvent *e) override;  // tooltips

private:
    void startAnim();
    void stepAnim();
    static constexpr int kLogo = 2000;
    QRect areaRect(int i) const;
    QRect logoRect() const;
    QRect hitRect(int h) const;
    int hit(const QPoint &pos) const;  // 0.. areas, 1000+ tools, kLogo, -1 nothing
    QList<QPair<theme::Icon, QString>> areas_, tools_;
    QString logoTip_;
    int current_ = -1, hover_ = -1;  // -1: Home, shown by the logo
    double activeY_ = 0.0;
    bool activeYInit_ = false;
    double hoverAlpha_ = 0.0;
    double hoverY_ = 0.0;
    QTimer animTimer_;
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
    QSize sizeHint() const override { return {600, 54}; }
    QSize minimumSizeHint() const override { return {120, 54}; }

protected:
    void paintEvent(QPaintEvent *) override;

private:
    QString title_;
    QList<std::tuple<QString, QString, QColor>> chips_;
};

// ---------------------------------------------------------------- mission card
// "OP: NAME" with a phase pill and label/value rows, floating over the map's top-left corner.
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
// The mint-crowned glass panel: local model state, mission brief and latest insights.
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
