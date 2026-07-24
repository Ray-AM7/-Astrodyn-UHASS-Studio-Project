#include "astrodyn/Presets.hpp"
#include "astrodyn/Universe.hpp"
#include "astrodyn/astro.hpp"
#include "astrodyn/reachability/reachability.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QDockWidget>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLinearGradient>
#include <QMouseEvent>
#include <QRadialGradient>
#include <QWheelEvent>
#include <QHeaderView>
#include <QLabel>
#include <QMainWindow>
#include <QOpenGLWidget>
#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QPushButton>
#include <QRandomGenerator>
#include <QScrollArea>
#include <QSizePolicy>
#include <QSpinBox>
#include <QSplitter>
#include <QTabWidget>
#include <QTableWidget>
#include <QShortcut>
#include <QItemSelectionModel>
#include <QAbstractItemView>
#include <QTextEdit>
#include <QTimer>
#include <QToolBar>
#include <QAction>
#include <QVBoxLayout>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <memory>
#include <random>
#include <sstream>
#include <vector>

using namespace astrodyn;

namespace {

struct Star2D {
    Vec2 r_m;
    double brightness = 1.0;
    double size_px = 1.0;
};

enum class SceneMode {
    Sandbox,
    Reachability
};

struct QtAppState {
    Universe universe;
    PropagationMethod method = PropagationMethod::VelocityVerlet;
    double dt_s = 60.0;
    int steps_per_frame = 10;
    double meters_per_pixel = 1.0e6;
    Vec2 camera_center_m{0.0, 0.0};
    bool draw_true_sizes = true;
    bool show_stars = true;
    bool show_trails = true;
    bool show_labels = true;
    bool show_origin = true;
    bool paused = false;
    double impulse_delta_v_m_s = 10.0;
    double continuous_burn_accel_m_s2 = 0.001;
    double spawn_radius_m = 1.0e7;
    std::vector<Star2D> stars;
};

std::vector<Star2D> make_starfield(std::size_t count, double half_extent_m) {
    std::mt19937 rng(1234);
    std::uniform_real_distribution<double> pos(-half_extent_m, half_extent_m);
    std::uniform_real_distribution<double> bright(0.25, 1.0);
    std::uniform_real_distribution<double> sz(0.65, 2.2);
    std::vector<Star2D> stars;
    stars.reserve(count);
    for (std::size_t i = 0; i < count; ++i) stars.push_back({{pos(rng), pos(rng)}, bright(rng), sz(rng)});
    return stars;
}

QColor qcolor_for(const SpaceObject& obj, int alpha = 255) {
    return QColor(obj.colorR(), obj.colorG(), obj.colorB(), alpha);
}

QString sci(double v, int precision = 4) {
    return QString::number(v, 'e', precision);
}

Vec2 safe_unit(Vec2 v) {
    const double n = norm(v);
    if (n <= 1e-12) return {1.0, 0.0};
    return v / n;
}

class AstrodynView final : public QOpenGLWidget {
public:
    QtAppState* app = nullptr;
    SceneMode mode = SceneMode::Sandbox;

    ReachabilitySearchResult2D* reach = nullptr;
    LiveTracerFrame2D* live = nullptr;
    const ReachabilityProblem2D* problem = nullptr;

    bool show_live = true;
    bool show_pruned = true;
    bool show_routes = true;
    bool show_all_ranked_routes = true;
    int highlighted_route = -1;
    int playback_route = -1;
    bool playback_all_routes = false;
    double playback_t_s = 0.0;
    std::vector<int> displayed_routes;

    explicit AstrodynView(QWidget* parent = nullptr) : QOpenGLWidget(parent) {
        setMinimumSize(780, 540);
        setFocusPolicy(Qt::StrongFocus);
    }

    QPointF world_to_screen(Vec2 r_m) const {
        const auto sz = size();
        const Vec2 origin = render_origin();
        const Vec2 display = r_m - origin;
        return QPointF(
            sz.width() * 0.5 + (display.x - app->camera_center_m.x) / app->meters_per_pixel,
            sz.height() * 0.5 - (display.y - app->camera_center_m.y) / app->meters_per_pixel
        );
    }

    Vec2 screen_to_world(QPointF p) const {
        const auto sz = size();
        const Vec2 origin = render_origin();
        return {
            origin.x + app->camera_center_m.x + (p.x() - sz.width() * 0.5) * app->meters_per_pixel,
            origin.y + app->camera_center_m.y - (p.y() - sz.height() * 0.5) * app->meters_per_pixel
        };
    }

    QPointF nd_to_screen(Vec2 r) const {
        const auto sz = size();
        const double scale = 0.31 * std::min(sz.width(), sz.height());
        return QPointF(sz.width() * 0.5 + r.x * scale, sz.height() * 0.5 - r.y * scale);
    }

    double reach_render_time_s() const {
        if (mode != SceneMode::Reachability) return 0.0;
        if ((playback_route >= 0 || playback_all_routes) && playback_t_s >= 0.0) return playback_t_s;
        if (live) return live->time_s;
        return 0.0;
    }

    Vec2 render_origin() const {
        if (!app) return {0.0, 0.0};
        if (mode == SceneMode::Reachability && problem && !problem->bodies.empty()) {
            const double t = reach_render_time_s();
            Vec2 weighted{0.0, 0.0};
            double total_m = 0.0;
            for (const auto& b : problem->bodies) {
                const double m = std::max(0.0, b.state.m_kg);
                if (m <= 0.0) continue;
                weighted += m * reach_body_position_at(b, t);
                total_m += m;
            }
            if (total_m > 0.0) return weighted / total_m;
        }
        return app->universe.barycenterPosition();
    }

protected:
    void paintGL() override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        draw_background(p);

        if (mode == SceneMode::Reachability && problem)
            draw_reachability_world(p);
        else
            draw_world(p);

        if (mode == SceneMode::Reachability)
            draw_reachability(p);

        draw_hud(p);
    }

    void wheelEvent(QWheelEvent* event) override {
        if (!app) return;
        const QPointF pos = event->position();
        const Vec2 before = screen_to_world(pos);
        const double factor = event->angleDelta().y() > 0 ? 0.82 : 1.22;
        app->meters_per_pixel = std::clamp(app->meters_per_pixel * factor, 1.0, 1.0e15);
        const Vec2 after = screen_to_world(pos);
        app->camera_center_m += before - after;
        update();
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (!app) return;
        if (event->button() == Qt::RightButton) {
            dragging_ = true;
            last_mouse_ = event->pos();
        }
        if (event->button() == Qt::LeftButton) {
            const int idx = nearest_object(event->pos());
            if (idx >= 0) app->universe.selectIndex(idx);
            update();
        }
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event->button() == Qt::RightButton) dragging_ = false;
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (!app || !dragging_) return;
        const QPoint delta = event->pos() - last_mouse_;
        last_mouse_ = event->pos();
        app->camera_center_m.x -= delta.x() * app->meters_per_pixel;
        app->camera_center_m.y += delta.y() * app->meters_per_pixel;
        update();
    }

    void keyPressEvent(QKeyEvent* event) override {
        if (!app) return;
        switch (event->key()) {
            case Qt::Key_Space: app->universe.paused = !app->universe.paused; app->paused = app->universe.paused; break;
            case Qt::Key_B: app->universe.applyImpulsiveBurnToSelected(app->impulse_delta_v_m_s, true); break;
            case Qt::Key_N: app->universe.applyImpulsiveBurnToSelected(app->impulse_delta_v_m_s, false); break;
            case Qt::Key_T: app->universe.toggleContinuousBurnForSelected(); break;
            case Qt::Key_Tab: app->universe.selectNext(); break;
            case Qt::Key_Backtab: app->universe.selectPrevious(); break;
            case Qt::Key_C: for (auto& o : app->universe.objects()) o->clearTrail(); break;
            default: break;
        }
        update();
    }

private:
    bool dragging_ = false;
    QPoint last_mouse_;

    void draw_background(QPainter& p) {
        QLinearGradient g(rect().topLeft(), rect().bottomRight());
        g.setColorAt(0.0, QColor(4, 6, 16));
        g.setColorAt(0.55, QColor(8, 11, 30));
        g.setColorAt(1.0, QColor(11, 5, 22));
        p.fillRect(rect(), g);

        if (!app || !app->show_stars) return;
        p.setPen(Qt::NoPen);
        for (const auto& s : app->stars) {
            const QPointF q = world_to_screen(s.r_m);
            if (q.x() < 0 || q.x() > width() || q.y() < 0 || q.y() > height()) continue;
            const int b = static_cast<int>(120 + 135 * s.brightness);
            p.setBrush(QColor(b, b, b + 10, static_cast<int>(110 + 100 * s.brightness)));
            p.drawEllipse(q, s.size_px, s.size_px);
        }
    }

    void draw_hud(QPainter& p) {
        if (!app) return;
        p.setPen(QColor(220, 230, 255, 220));
        QFont f = p.font();
        f.setPointSize(10);
        p.setFont(f);
        QString modeName = mode == SceneMode::Sandbox ? "Sandbox" : "Trajectory Search";
        const double shown_t = mode == SceneMode::Reachability ? reach_render_time_s() : app->universe.timeS();
        const QString tlabel = mode == SceneMode::Reachability ? QString("checkpoint t+%1 d").arg(shown_t / DAY, 0, 'f', 3)
                                                            : QString("t=%1 d").arg(shown_t / DAY, 0, 'f', 3);
        p.drawText(14, 22, QString("%1 | %2 | %3 | scroll zoom, right-drag pan, left-click select, Space/B/N/T hotkeys")
            .arg(modeName)
            .arg(tlabel)
            .arg(QString::fromStdString(propagationMethodName(app->method))));
    }

    int nearest_object(QPointF mouse) const {
        int best = -1;
        double bestDist = 28.0;
        for (int i = 0; i < static_cast<int>(app->universe.objects().size()); ++i) {
            const auto& obj = *app->universe.objects()[i];
            const QPointF q = world_to_screen(obj.position());
            const double dx = q.x() - mouse.x();
            const double dy = q.y() - mouse.y();
            const double d = std::sqrt(dx*dx + dy*dy);
            if (d < bestDist) { bestDist = d; best = i; }
        }
        return best;
    }

    void draw_world(QPainter& p) {
        if (!app) return;
        if (app->show_origin) {
            const QPointF o = world_to_screen(app->universe.barycenterPosition());
            p.setPen(QPen(QColor(255,255,255,80), 1.0));
            p.drawLine(QPointF(o.x()-12, o.y()), QPointF(o.x()+12, o.y()));
            p.drawLine(QPointF(o.x(), o.y()-12), QPointF(o.x(), o.y()+12));
        }

        if (app->show_trails) {
            for (const auto& objPtr : app->universe.objects()) {
                const auto& obj = *objPtr;
                if (!obj.isTrailEnabled() || obj.trail().size() < 2) continue;
                QPainterPath path;
                bool first = true;
                const auto& tr = obj.trail();
                const std::size_t stride = std::max<std::size_t>(1, tr.size() / 1800);
                for (std::size_t ti = 0; ti < tr.size(); ti += stride) {
                    QPointF q = world_to_screen(tr[ti]);
                    if (first) { path.moveTo(q); first = false; }
                    else path.lineTo(q);
                }
                if (!tr.empty()) {
                    QPointF q = world_to_screen(tr.back());
                    if (first) path.moveTo(q); else path.lineTo(q);
                }
                p.setPen(QPen(qcolor_for(obj, obj.isSelected() ? 170 : 90), obj.isSelected() ? 1.7 : 1.0));
                p.drawPath(path);
            }
        }

        for (const auto& objPtr : app->universe.objects()) {
            const auto& obj = *objPtr;
            const QPointF q = world_to_screen(obj.position());
            double rp = app->draw_true_sizes ? obj.radiusM() / app->meters_per_pixel : obj.drawRadiusPx();
            if (obj.isSelected()) rp = std::max(rp, 4.0);
            rp = std::clamp(rp, 1.2, 45.0);
            QColor color = qcolor_for(obj, obj.isGravityEnabled() || obj.kind() == SpaceObjectKind::SpaceCraft || obj.kind() == SpaceObjectKind::TestParticle ? 255 : 120);
            QRadialGradient rg(q, rp * 1.4);
            rg.setColorAt(0.0, color.lighter(155));
            rg.setColorAt(0.65, color);
            rg.setColorAt(1.0, QColor(color.red()/3, color.green()/3, color.blue()/3, 30));
            p.setBrush(rg);
            p.setPen(obj.isSelected() ? QPen(QColor(255,255,255), 2.2) : Qt::NoPen);
            p.drawEllipse(q, rp, rp);

            if (app->show_labels) {
                p.setPen(obj.isSelected() ? QColor(255,255,255) : QColor(210,220,245,190));
                p.drawText(q + QPointF(rp + 6, -rp - 5), QString::fromStdString(obj.name()));
            }
        }

        const SpaceObject* selected = app->universe.selected();
        if (selected) {
            const QPointF q = world_to_screen(selected->position());
            const QPointF v = world_to_screen(selected->position() + selected->velocity() * std::max(1.0, app->dt_s * 180.0));
            p.setPen(QPen(QColor(255,255,255,160), 1.5));
            p.drawLine(q, v);
        }
    }


    void draw_reachability_world(QPainter& p) {
        if (!app || !problem) return;
        const double t = reach_render_time_s();
        if (app->show_origin) {
            const QPointF o = world_to_screen(render_origin());
            p.setPen(QPen(QColor(255,255,255,80), 1.0));
            p.drawLine(QPointF(o.x()-12, o.y()), QPointF(o.x()+12, o.y()));
            p.drawLine(QPointF(o.x(), o.y()-12), QPointF(o.x(), o.y()+12));
        }
        for (int i = 0; i < static_cast<int>(problem->bodies.size()); ++i) {
            const auto& b = problem->bodies[static_cast<std::size_t>(i)];
            const QPointF q = world_to_screen(reach_body_position_at(b, t));
            double rp = app->draw_true_sizes ? b.radius_m / app->meters_per_pixel : (b.radius_m > 0.0 ? 7.0 : 3.0);
            rp = std::clamp(rp, 1.4, 46.0);
            QColor color = i == 0 ? QColor(80, 150, 255) : (i == 1 ? QColor(210, 210, 220) : QColor(180, 160, 120));
            QRadialGradient rg(q, rp * 1.4);
            rg.setColorAt(0.0, color.lighter(155));
            rg.setColorAt(0.70, color);
            rg.setColorAt(1.0, QColor(color.red()/3, color.green()/3, color.blue()/3, 30));
            p.setBrush(rg);
            p.setPen(Qt::NoPen);
            p.drawEllipse(q, rp, rp);
            if (app->show_labels) {
                p.setPen(QColor(235,240,255,210));
                p.drawText(q + QPointF(rp + 6, -rp - 5), QString::fromStdString(b.name) + QString("  t+%1 d").arg(t / DAY, 0, 'f', 2));
            }
        }
    }

    void draw_reachability(QPainter& p) {
        if (!app) return;
        if (reach && show_routes) {
            std::vector<int> route_indices;
            if (!displayed_routes.empty()) {
                route_indices = displayed_routes;
            } else if (show_all_ranked_routes) {
                const std::size_t n = std::min<std::size_t>(reach->ranked_paths.size(), 75);
                for (std::size_t i = 0; i < n; ++i) route_indices.push_back(static_cast<int>(i));
            } else if (highlighted_route >= 0) {
                route_indices.push_back(highlighted_route);
            } else if (!reach->ranked_paths.empty()) {
                route_indices.push_back(0);
            }
            for (std::size_t ri = 0; ri < route_indices.size(); ++ri) {
                const int idx = route_indices[ri];
                if (idx < 0 || idx >= static_cast<int>(reach->ranked_paths.size())) continue;
                const auto& route = reach->ranked_paths[static_cast<std::size_t>(idx)];
                if (route.samples.size() < 2) continue;
                QPainterPath path;
                bool first = true;
                const std::size_t stride = std::max<std::size_t>(1, route.samples.size() / 1200);
                for (std::size_t si = 0; si < route.samples.size(); si += stride) {
                    const auto& s = route.samples[si];
                    QPointF q = world_to_screen(s.state.r_m);
                    if (first) { path.moveTo(q); first = false; }
                    else path.lineTo(q);
                }
                const auto& last = route.samples.back();
                QPointF lastQ = world_to_screen(last.state.r_m);
                if (first) path.moveTo(lastQ); else path.lineTo(lastQ);
                const bool hi = idx == highlighted_route || idx == playback_route || ri == 0;
                p.setPen(QPen(hi ? QColor(90, 255, 180, 235) : QColor(80, 200, 255, 80), hi ? 2.5 : 1.0));
                p.drawPath(path);
            }
        }
        if (live && show_live) {
            p.setPen(Qt::NoPen);
            const bool blink = (static_cast<int>(live->time_s / 180.0) % 2) == 0;
            if (!live->live_points.empty()) {
                for (const auto& lp : live->live_points) {
                    if (lp.continuous_thrusting) {
                        p.setBrush(blink ? QColor(255, 205, 70, 230) : QColor(255, 130, 55, 170));
                        p.drawEllipse(world_to_screen(lp.state.r_m), 3.4, 3.4);
                    } else if (lp.impulse_fired) {
                        p.setBrush(QColor(255, 245, 130, 210));
                        p.drawEllipse(world_to_screen(lp.state.r_m), 3.0, 3.0);
                    } else {
                        p.setBrush(QColor(90, 255, 210, 145));
                        p.drawEllipse(world_to_screen(lp.state.r_m), 2.0, 2.0);
                    }
                }
            } else {
                p.setBrush(QColor(90, 255, 210, 145));
                for (const auto& s : live->live_states) p.drawEllipse(world_to_screen(s.r_m), 2.0, 2.0);
            }
        }
        if (live && show_pruned) {
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(255, 100, 75, 75));
            for (const auto& s : live->pruned_states) p.drawEllipse(world_to_screen(s.r_m), 1.6, 1.6);
        }
        if (reach && playback_all_routes) {
            p.setPen(QPen(QColor(255,255,255,130), 1.0));
            std::vector<int> anim_indices = displayed_routes;
            if (anim_indices.empty()) {
                const std::size_t n = std::min<std::size_t>(reach->ranked_paths.size(), 80);
                for (std::size_t ri = 0; ri < n; ++ri) anim_indices.push_back(static_cast<int>(ri));
            }
            for (std::size_t ri = 0; ri < anim_indices.size(); ++ri) {
                const int idx = anim_indices[ri];
                if (idx < 0 || idx >= static_cast<int>(reach->ranked_paths.size())) continue;
                const auto& route = reach->ranked_paths[static_cast<std::size_t>(idx)];
                if (route.samples.empty()) continue;
                const ReachSample2D* best = &route.samples.front();
                for (const auto& s : route.samples) if (std::abs(s.time_s - playback_t_s) < std::abs(best->time_s - playback_t_s)) best = &s;
                bool near_burn = false;
                for (const auto& m : route.maneuvers) {
                    if (std::abs(m.time_s - playback_t_s) < 0.5 * std::max(60.0, app->dt_s * app->steps_per_frame)) { near_burn = true; break; }
                }
                p.setBrush(near_burn ? QColor(255, 205, 70, 220) : QColor(255, 245, 130, 120));
                p.drawEllipse(world_to_screen(best->state.r_m), ri == 0 ? 5.5 : 3.5, ri == 0 ? 5.5 : 3.5);
            }
        }
        if (reach && playback_route >= 0 && playback_route < static_cast<int>(reach->ranked_paths.size())) {
            const auto& route = reach->ranked_paths[static_cast<std::size_t>(playback_route)];
            if (!route.samples.empty()) {
                const ReachSample2D* best = &route.samples.front();
                for (const auto& s : route.samples) if (std::abs(s.time_s - playback_t_s) < std::abs(best->time_s - playback_t_s)) best = &s;
                bool near_burn = false;
                for (const auto& m : route.maneuvers) {
                    if (std::abs(m.time_s - playback_t_s) < 0.5 * std::max(60.0, app->dt_s * app->steps_per_frame)) { near_burn = true; break; }
                }
                p.setPen(QPen(QColor(255,255,255), 2.5));
                p.setBrush(near_burn ? QColor(255, 205, 70) : QColor(255, 245, 130));
                p.drawEllipse(world_to_screen(best->state.r_m), 6.0, 6.0);
            }
        }
    }

};

class DiagnosticPlotWidget final : public QWidget {
public:
    const QtAppState* app = nullptr;
    const ReachabilitySearchResult2D* reach = nullptr;
    const ReachabilityProblem2D* problem = nullptr;
    const LiveTracerFrame2D* live = nullptr;
    int route_index = -1;
    int live_preview_index = -1;
    int reference_body_index = -1;
    int source_mode = 0; // 0 selected ranked route, 1 live tracer preview, 2 selected object snapshot
    bool show_phase_grid_cloud = true;
    bool show_live_cloud = true;

    explicit DiagnosticPlotWidget(QWidget* parent = nullptr) : QWidget(parent) {
        setMinimumSize(560, 360);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.fillRect(rect(), QColor(7, 9, 20));
        p.setPen(QColor(220, 230, 255));
        p.drawText(12, 20, "Trajectory diagnostics: energy, phase space, and velocity-radius views");

        const int gap = 12;
        const int top = 34;
        const int w = (width() - 3 * gap) / 2;
        const int h = (height() - top - 3 * gap) / 2;
        QRect r1(gap, top, w, h);
        QRect r2(2*gap + w, top, w, h);
        QRect r3(gap, top + h + gap, w, h);
        QRect r4(2*gap + w, top + h + gap, w, h);

        std::vector<ReachDiagnosticPoint2D> d = selected_diagnostics();
        if (d.empty()) {
            p.setPen(QColor(180, 190, 215));
            p.drawText(rect().adjusted(20, 50, -20, -20), Qt::TextWordWrap,
                       "Run a search and select a ranked route, or select a live preview/object. The phase-space cloud will use live tracer/grid snapshots when available.");
            return;
        }

        draw_energy_panel(p, r1, d);
        draw_phase_panel(p, r2, d);
        draw_radial_phase_panel(p, r3, d);
        draw_speed_radius_panel(p, r4, d);
    }

private:
    std::vector<ReachDiagnosticPoint2D> selected_diagnostics() const {
        if (problem && reach && source_mode == 0 && route_index >= 0 && route_index < static_cast<int>(reach->ranked_paths.size())) {
            return compute_reach_diagnostics(reach->ranked_paths[static_cast<std::size_t>(route_index)], *problem, reference_body_index);
        }
        if (problem && live && source_mode == 1 && live_preview_index >= 0 && live_preview_index < static_cast<int>(live->live_path_previews.size())) {
            return compute_reach_diagnostics(live->live_path_previews[static_cast<std::size_t>(live_preview_index)], *problem, reference_body_index);
        }
        if (problem && app && source_mode == 2 && app->universe.selected()) {
            const auto* obj = app->universe.selected();
            State2D s{obj->position(), obj->velocity(), obj->massKg()};
            return {compute_reach_diagnostic_point(s, app->universe.timeS(), *problem, reference_body_index)};
        }
        if (problem && reach && !reach->ranked_paths.empty()) {
            return compute_reach_diagnostics(reach->ranked_paths.front(), *problem, reference_body_index);
        }
        return {};
    }

    template <typename F>
    std::vector<QPointF> make_points(const std::vector<ReachDiagnosticPoint2D>& d, F f) const {
        std::vector<QPointF> pts;
        pts.reserve(d.size());
        for (const auto& x : d) {
            const auto v = f(x);
            pts.emplace_back(v.first, v.second);
        }
        return pts;
    }

    QRectF bounds(const std::vector<QPointF>& pts) const {
        if (pts.empty()) return QRectF(0,0,1,1);
        double xmin = pts[0].x(), xmax = pts[0].x(), ymin = pts[0].y(), ymax = pts[0].y();
        for (const auto& q : pts) { xmin = std::min(xmin, q.x()); xmax = std::max(xmax, q.x()); ymin = std::min(ymin, q.y()); ymax = std::max(ymax, q.y()); }
        if (std::abs(xmax - xmin) < 1e-12) { xmax += 1; xmin -= 1; }
        if (std::abs(ymax - ymin) < 1e-12) { ymax += 1; ymin -= 1; }
        const double dx = xmax - xmin, dy = ymax - ymin;
        return QRectF(xmin - 0.06*dx, ymin - 0.08*dy, 1.12*dx, 1.16*dy);
    }

    QPointF map_to_rect(QPointF q, QRectF b, QRect r) const {
        const double x = r.left() + (q.x() - b.left()) / b.width() * r.width();
        const double y = r.bottom() - (q.y() - b.top()) / b.height() * r.height();
        return {x, y};
    }

    void frame(QPainter& p, QRect r, const QString& title, const QString& xlabel, const QString& ylabel) const {
        p.setPen(QPen(QColor(65, 86, 130), 1));
        p.setBrush(QColor(10, 15, 31));
        p.drawRoundedRect(r, 8, 8);
        p.setPen(QColor(225, 232, 255));
        p.drawText(r.adjusted(10, 8, -10, -8), title);
        p.setPen(QColor(150, 163, 200));
        p.drawText(r.adjusted(10, 0, -10, -8), Qt::AlignLeft | Qt::AlignBottom, ylabel);
        p.drawText(r.adjusted(10, 0, -10, -8), Qt::AlignRight | Qt::AlignBottom, xlabel);
    }

    void polyline(QPainter& p, QRect r, const std::vector<QPointF>& pts, QColor color, QRectF forced = QRectF()) const {
        if (pts.empty()) return;
        QRect plot = r.adjusted(42, 30, -16, -28);
        QRectF b = forced.isNull() ? bounds(pts) : forced;
        QPainterPath path;
        bool first = true;
        for (const auto& q : pts) {
            QPointF m = map_to_rect(q, b, plot);
            if (first) { path.moveTo(m); first = false; } else path.lineTo(m);
        }
        p.setPen(QPen(color, pts.size() == 1 ? 0 : 1.7));
        if (pts.size() > 1) p.drawPath(path);
        p.setBrush(color);
        p.setPen(Qt::NoPen);
        for (std::size_t i = 0; i < pts.size(); i += std::max<std::size_t>(1, pts.size()/220)) p.drawEllipse(map_to_rect(pts[i], b, plot), 1.7, 1.7);
    }

    void scatter_extra(QPainter& p, QRect r, const std::vector<QPointF>& base, const std::vector<QPointF>& extra, QColor color) const {
        if (extra.empty()) return;
        QRect plot = r.adjusted(42, 30, -16, -28);
        std::vector<QPointF> all = base;
        all.insert(all.end(), extra.begin(), extra.end());
        QRectF b = bounds(all);
        p.setPen(Qt::NoPen);
        p.setBrush(color);
        const std::size_t stride = std::max<std::size_t>(1, extra.size() / 1800);
        for (std::size_t i = 0; i < extra.size(); i += stride) p.drawEllipse(map_to_rect(extra[i], b, plot), 1.2, 1.2);
    }

    std::vector<QPointF> live_phase_cloud(bool radial) const {
        std::vector<QPointF> pts;
        if (!problem || !live || !show_live_cloud) return pts;
        pts.reserve(live->live_points.size());
        for (const auto& lp : live->live_points) {
            auto d = compute_reach_diagnostic_point(lp.state, lp.time_s, *problem, reference_body_index);
            if (radial) pts.emplace_back(d.radius_m / 1000.0, d.radial_velocity_m_s);
            else pts.emplace_back(d.x_m / 1000.0, d.vx_m_s);
        }
        return pts;
    }

    std::vector<QPointF> grid_phase_cloud(bool radial) const {
        std::vector<QPointF> pts;
        if (!problem || !live || !show_phase_grid_cloud) return pts;
        pts.reserve(live->phase_grid_points.size());
        for (const auto& gp : live->phase_grid_points) {
            auto d = compute_reach_diagnostic_point(gp.state_center, gp.time_s, *problem, reference_body_index);
            if (radial) pts.emplace_back(d.radius_m / 1000.0, d.radial_velocity_m_s);
            else pts.emplace_back(d.x_m / 1000.0, d.vx_m_s);
        }
        return pts;
    }

    void draw_energy_panel(QPainter& p, QRect r, const std::vector<ReachDiagnosticPoint2D>& d) const {
        frame(p, r, "specific energy / potential vs time", "time (days)", "J/kg");
        auto pot = make_points(d, [](const auto& x){ return std::pair<double,double>{x.time_s / DAY, x.potential_J_kg}; });
        auto en = make_points(d, [](const auto& x){ return std::pair<double,double>{x.time_s / DAY, x.specific_energy_J_kg}; });
        std::vector<QPointF> all = pot; all.insert(all.end(), en.begin(), en.end());
        QRectF b = bounds(all);
        polyline(p, r, pot, QColor(110, 190, 255), b);
        polyline(p, r, en, QColor(255, 210, 110), b);
        p.setPen(QColor(175, 190, 220));
        p.drawText(r.adjusted(12, 24, -12, -12), "blue = potential, gold = specific orbital/total energy");
    }

    void draw_phase_panel(QPainter& p, QRect r, const std::vector<ReachDiagnosticPoint2D>& d) const {
        frame(p, r, "phase-space slice: x vs vx", "x rel. km", "vx m/s");
        auto pts = make_points(d, [](const auto& x){ return std::pair<double,double>{x.x_m / 1000.0, x.vx_m_s}; });
        auto extra = grid_phase_cloud(false);
        auto livePts = live_phase_cloud(false);
        scatter_extra(p, r, pts, extra, QColor(80, 100, 190, 70));
        scatter_extra(p, r, pts, livePts, QColor(90, 255, 210, 95));
        polyline(p, r, pts, QColor(255, 245, 130));
    }

    void draw_radial_phase_panel(QPainter& p, QRect r, const std::vector<ReachDiagnosticPoint2D>& d) const {
        frame(p, r, "radial phase slice: r vs vr", "r km", "vr m/s");
        auto pts = make_points(d, [](const auto& x){ return std::pair<double,double>{x.radius_m / 1000.0, x.radial_velocity_m_s}; });
        scatter_extra(p, r, pts, grid_phase_cloud(true), QColor(80, 100, 190, 70));
        scatter_extra(p, r, pts, live_phase_cloud(true), QColor(90, 255, 210, 95));
        polyline(p, r, pts, QColor(255, 245, 130));
    }

    void draw_speed_radius_panel(QPainter& p, QRect r, const std::vector<ReachDiagnosticPoint2D>& d) const {
        frame(p, r, "velocity vs radius", "r km", "speed m/s");
        auto pts = make_points(d, [](const auto& x){ return std::pair<double,double>{x.radius_m / 1000.0, x.speed_m_s}; });
        polyline(p, r, pts, QColor(150, 255, 170));
    }
};

class NoWheelComboBox final : public QComboBox {
public:
    using QComboBox::QComboBox;
protected:
    void wheelEvent(QWheelEvent* event) override {
        event->ignore();
    }
};

class NoWheelSpinBox final : public QSpinBox {
public:
    using QSpinBox::QSpinBox;
protected:
    void wheelEvent(QWheelEvent* event) override {
        event->ignore();
    }
};

class NoWheelDoubleSpinBox final : public QDoubleSpinBox {
public:
    using QDoubleSpinBox::QDoubleSpinBox;
protected:
    void wheelEvent(QWheelEvent* event) override {
        event->ignore();
    }
};

class RouteTableItem final : public QTableWidgetItem {
public:
    using QTableWidgetItem::QTableWidgetItem;
    bool operator<(const QTableWidgetItem& other) const override {
        bool okA = false, okB = false;
        const double a = text().toDouble(&okA);
        const double b = other.text().toDouble(&okB);
        if (okA && okB) return a < b;
        return QTableWidgetItem::operator<(other);
    }
};

class MainWindow final : public QMainWindow {
public:
    MainWindow() {
        app_.stars = make_starfield(2400, 6.0e12);
        load_earth_moon();
        setWindowTitle("Astrodyn - Constraint-Driven Trajectory Search");
        resize(1680, 980);
        apply_theme();
        build_ui();
        rebuild_object_lists();
        if (target_body_combo_ && target_body_combo_->count() > 1) target_body_combo_->setCurrentIndex(1);
        if (reach_frame_combo_) { const int idx = reach_frame_combo_->findData(-2); if (idx >= 0) reach_frame_combo_->setCurrentIndex(idx); }
        if (target_velocity_ref_combo_) { const int idx = target_velocity_ref_combo_->findData(-2); if (idx >= 0) target_velocity_ref_combo_->setCurrentIndex(idx); }
        if (flyby_body_combo_ && flyby_body_combo_->count() > 1) flyby_body_combo_->setCurrentIndex(1);
        set_target_from_combo();
        update_selected_info();
        timer_ = new QTimer(this);
        connect(timer_, &QTimer::timeout, [this](){ tick(); });
        timer_->start(16);
    }

private:
    struct UniverseCheckpoint {
        bool valid = false;
        double sim_time_s = 0.0;
        int selected_index = -1;
        std::vector<State2D> states;
    };

    QtAppState app_;
    ReachabilitySearchResult2D reach_;
    LiveTracerFrame2D live_;
    ReachabilityProblem2D last_reach_problem_;
    bool have_last_reach_problem_ = false;

    AstrodynView* sandbox_view_ = nullptr;
    AstrodynView* reach_view_ = nullptr;
    DiagnosticPlotWidget* diag_plot_ = nullptr;
    QTableWidget* route_table_ = nullptr;
    QTextEdit* log_ = nullptr;
    QTabWidget* tabs_ = nullptr;
    QComboBox* selected_combo_ = nullptr;
    QComboBox* preset_combo_ = nullptr;
    QComboBox* reach_source_combo_ = nullptr;
    QComboBox* target_body_combo_ = nullptr;
    QComboBox* target_velocity_ref_combo_ = nullptr;
    QComboBox* reach_frame_combo_ = nullptr;
    QComboBox* flyby_body_combo_ = nullptr;
    QComboBox* search_focus_combo_ = nullptr; // deprecated/hidden; kept so old code paths stay harmless
    QComboBox *rank1_combo_ = nullptr, *rank2_combo_ = nullptr, *rank3_combo_ = nullptr;
    QCheckBox *rank1_max_ = nullptr, *rank2_max_ = nullptr, *rank3_max_ = nullptr;
    QLabel* selected_info_ = nullptr;
    QDoubleSpinBox *target_x_km_ = nullptr, *target_y_km_ = nullptr, *target_vx_ = nullptr, *target_vy_ = nullptr;
    QDoubleSpinBox *target_pos_tol_km_ = nullptr, *target_vel_tol_ = nullptr, *max_time_days_ = nullptr, *max_dv_ = nullptr, *min_alt_km_ = nullptr;
    QDoubleSpinBox *max_impulse_ = nullptr, *burn_probability_ = nullptr, *thrust_probability_ = nullptr;
    QDoubleSpinBox *high_impulse_accel_ = nullptr, *high_impulse_min_s_ = nullptr, *high_impulse_max_s_ = nullptr, *post_arrival_hours_ = nullptr;
    QSpinBox* tracer_count_ = nullptr;
    QCheckBox *require_velocity_ = nullptr, *require_flyby_ = nullptr, *oberth_ = nullptr, *flyby_bias_ = nullptr, *gateway_bias_ = nullptr, *weak_bias_ = nullptr, *lambert_bias_ = nullptr;
    QCheckBox *prograde_retrograde_only_ = nullptr;
    QComboBox* orbital_energy_combo_ = nullptr;
    QCheckBox *sample_source_orbit_ = nullptr;
    QCheckBox *initial_velocity_perturb_ = nullptr;
    QComboBox* initial_set_combo_ = nullptr;
    QCheckBox *strict_4d_grid_ = nullptr, *gap_offspring_ = nullptr;
    QCheckBox *show_live_ = nullptr, *show_pruned_ = nullptr, *show_routes_ = nullptr, *show_all_routes_ = nullptr;
    QGroupBox *impulse_settings_box_ = nullptr, *thrust_settings_box_ = nullptr;
    QPushButton* stop_search_button_ = nullptr;
    bool reach_search_running_ = false;
    bool reach_cancel_requested_ = false;
    bool clear_after_cancel_ = false;
    bool pre_search_paused_ = false;
    QComboBox* control_mode_combo_ = nullptr;
    QComboBox* thrust_arc_mode_combo_ = nullptr;
    QComboBox* pruning_mode_combo_ = nullptr;
    QComboBox* phase_frame_combo_ = nullptr;
    QComboBox* phase_frame_primary_combo_ = nullptr;
    QComboBox* phase_frame_secondary_combo_ = nullptr;
    QSpinBox* boundary_angle_bins_ = nullptr;
    QSpinBox* boundary_vel_bins_ = nullptr;
    QDoubleSpinBox* boundary_thickness_km_ = nullptr;
    QCheckBox* boundary_target_axis_ = nullptr;
    QComboBox* diag_source_combo_ = nullptr;
    QComboBox* diag_ref_combo_ = nullptr;
    QSpinBox* diag_live_preview_ = nullptr;
    QCheckBox* diag_phase_grid_ = nullptr;
    QCheckBox* diag_live_cloud_ = nullptr;
    QDoubleSpinBox *continuous_accel_ = nullptr, *hold_s_ = nullptr, *initial_pos_sigma_km_ = nullptr, *initial_vel_sigma_ = nullptr, *ray_dt_s_ = nullptr;
    QSpinBox *live_stride_ = nullptr, *max_live_draw_ = nullptr, *max_pruned_draw_ = nullptr;
    QTimer* timer_ = nullptr;
    int playback_route_ = -1;
    double playback_time_s_ = 0.0;
    bool route_playing_ = false;
    bool play_all_routes_ = false;
    ReachRouteRefinement2D pending_refinement_;
    UniverseCheckpoint reach_checkpoint_;
    QPushButton* checkpoint_button_ = nullptr;
    QCheckBox* offline_search_ = nullptr;
    std::vector<int> selected_route_indices_;

    QDoubleSpinBox* spin(double min, double max, double val, int decimals = 3) {
        auto* s = new NoWheelDoubleSpinBox;
        s->setRange(min, max);
        s->setDecimals(decimals);
        s->setValue(val);
        s->setSingleStep(std::max(1.0, std::abs(val) * 0.05));
        return s;
    }

    void apply_theme() {
        qApp->setStyleSheet(R"(
            QMainWindow, QWidget { background: #070914; color: #d9e7ff; font-family: Inter, Segoe UI, Arial; }
            QTabWidget::pane { border: 1px solid #22314d; background: #090d1d; }
            QTabBar::tab { background: #11182b; color: #bfcdf0; padding: 8px 14px; border: 1px solid #263550; border-bottom: none; }
            QTabBar::tab:selected { background: #1b2744; color: white; }
            QGroupBox { border: 1px solid #28395d; border-radius: 8px; margin-top: 10px; padding: 10px; color: #e7f0ff; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
            QPushButton { background: #1d2f55; border: 1px solid #38598c; border-radius: 6px; padding: 6px 10px; color: #e8f0ff; }
            QPushButton:hover { background: #28457a; }
            QPushButton:pressed { background: #14223d; }
            QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox, QTextEdit, QTableWidget { background: #0b1021; color: #e8f0ff; border: 1px solid #263a61; border-radius: 5px; padding: 3px; }
            QHeaderView::section { background: #16223c; color: #e8f0ff; border: 1px solid #2d4168; padding: 4px; }
            QCheckBox { color: #d9e7ff; }
            QLabel { color: #d9e7ff; }
        )");
    }

    void build_ui() {
        setDockOptions(QMainWindow::AllowNestedDocks | QMainWindow::AllowTabbedDocks | QMainWindow::AnimatedDocks);
        tabs_ = new QTabWidget;
        tabs_->addTab(build_sandbox_tab(), "Sandbox / Phase 1 Controls");
        tabs_->addTab(build_reach_tab(), "Trajectory Search");
        tabs_->addTab(build_routes_tab(), "Trajectory Families / Solutions");
        tabs_->addTab(build_diagnostics_tab(), "Phase / Diagnostics");
        setCentralWidget(tabs_);
        connect(tabs_, &QTabWidget::currentChanged, [this](int idx){
            if (reach_search_running_ && idx != 1) {
                tabs_->blockSignals(true);
                tabs_->setCurrentIndex(1);
                tabs_->blockSignals(false);
                append_log("Stop the ray search before leaving the Reachability tab.");
            }
        });
        build_main_toolbar();
        build_reachability_dock();
        build_diagnostics_dock();

        // Global shortcuts, so B/N work even when a spin box, table, or tab has focus.
        auto* bShortcut = new QShortcut(QKeySequence(Qt::Key_B), this);
        connect(bShortcut, &QShortcut::activated, [this](){ app_.universe.applyImpulsiveBurnToSelected(app_.impulse_delta_v_m_s, true); refresh(); });
        auto* nShortcut = new QShortcut(QKeySequence(Qt::Key_N), this);
        connect(nShortcut, &QShortcut::activated, [this](){ app_.universe.applyImpulsiveBurnToSelected(app_.impulse_delta_v_m_s, false); refresh(); });
    }

    QWidget* build_sandbox_tab() {
        auto* root = new QWidget;
        auto* split = new QSplitter;
        auto* layout = new QHBoxLayout(root);
        layout->addWidget(split);
        auto* left = new QWidget;
        auto* leftLayout = new QVBoxLayout(left);
        leftLayout->addWidget(build_simulation_group());
        leftLayout->addWidget(build_objects_group());
        leftLayout->addWidget(build_selected_group(), 1);
        leftLayout->addWidget(build_view_group());

        sandbox_view_ = make_view(SceneMode::Sandbox);
        split->addWidget(left);
        split->addWidget(sandbox_view_);
        split->setStretchFactor(1, 1);
        return root;
    }

    AstrodynView* make_view(SceneMode mode) {
        auto* v = new AstrodynView;
        v->app = &app_;
        v->mode = mode;
        v->reach = &reach_;
        v->live = &live_;
        return v;
    }

    QGroupBox* build_simulation_group() {
        auto* box = new QGroupBox("Simulation");
        auto* f = new QFormLayout(box);
        auto* row = new QHBoxLayout;
        auto* play = new QPushButton("Play / Pause");
        auto* step = new QPushButton("Step Once");
        auto* clear = new QPushButton("Clear Trails");
        row->addWidget(play); row->addWidget(step); row->addWidget(clear);
        f->addRow(row);

        auto* dt = spin(0.001, 1e7, app_.dt_s, 3);
        auto* spf = new NoWheelSpinBox; spf->setRange(1, 10000); spf->setValue(app_.steps_per_frame);
        auto* method = new NoWheelComboBox; method->addItems({"Symplectic Euler", "Velocity Verlet", "RK4"}); method->setCurrentIndex(1);
        preset_combo_ = new NoWheelComboBox; preset_combo_->addItems({"Blank", "Earth-Moon + Spacecraft", "Full Solar System"}); preset_combo_->setCurrentIndex(1);
        auto* load = new QPushButton("Load Preset");
        f->addRow("dt (s)", dt);
        f->addRow("steps/frame", spf);
        f->addRow("integrator", method);
        f->addRow("preset", preset_combo_);
        f->addRow(load);

        connect(play, &QPushButton::clicked, [this](){ app_.universe.paused = !app_.universe.paused; app_.paused = app_.universe.paused; });
        connect(step, &QPushButton::clicked, [this](){ app_.universe.propagate(app_.dt_s, app_.method); refresh(); });
        connect(clear, &QPushButton::clicked, [this](){ for (auto& o : app_.universe.objects()) o->clearTrail(); refresh(); });
        connect(dt, qOverload<double>(&QDoubleSpinBox::valueChanged), [this](double v){ app_.dt_s = v; });
        connect(spf, qOverload<int>(&QSpinBox::valueChanged), [this](int v){ app_.steps_per_frame = v; });
        connect(method, qOverload<int>(&QComboBox::currentIndexChanged), [this](int i){ app_.method = static_cast<PropagationMethod>(i); });
        connect(load, &QPushButton::clicked, [this](){ load_selected_preset(); });
        return box;
    }

    QGroupBox* build_objects_group() {
        auto* box = new QGroupBox("Objects");
        auto* v = new QVBoxLayout(box);
        selected_combo_ = new NoWheelComboBox;
        v->addWidget(selected_combo_);
        auto* spawn = spin(1.0, 1e13, app_.spawn_radius_m, 3);
        v->addWidget(new QLabel("spawn orbital radius (m)"));
        v->addWidget(spawn);
        auto* addRow1 = new QHBoxLayout;
        auto* addLarge = new QPushButton("Add LargeBody");
        auto* addSmall = new QPushButton("Add SmallBody");
        addRow1->addWidget(addLarge); addRow1->addWidget(addSmall);
        auto* addRow2 = new QHBoxLayout;
        auto* addCraft = new QPushButton("Add SpaceCraft");
        auto* addTest = new QPushButton("Add TestParticle");
        addRow2->addWidget(addCraft); addRow2->addWidget(addTest);
        auto* remove = new QPushButton("Remove Selected");
        v->addLayout(addRow1); v->addLayout(addRow2); v->addWidget(remove);
        connect(selected_combo_, qOverload<int>(&QComboBox::currentIndexChanged), [this](int i){ if (i >= 0) { app_.universe.selectIndex(i); refresh_selected_only(); }});
        connect(spawn, qOverload<double>(&QDoubleSpinBox::valueChanged), [this](double x){ app_.spawn_radius_m = x; app_.universe.spawnDistanceFromSelected_m = x; });
        connect(addLarge, &QPushButton::clicked, [this](){ app_.universe.addLargeBody(); reach_checkpoint_.valid = false; rebuild_object_lists(); refresh(); });
        connect(addSmall, &QPushButton::clicked, [this](){ app_.universe.addSmallBody(); reach_checkpoint_.valid = false; rebuild_object_lists(); refresh(); });
        connect(addCraft, &QPushButton::clicked, [this](){ app_.universe.addSpaceCraft(); reach_checkpoint_.valid = false; rebuild_object_lists(); refresh(); });
        connect(addTest, &QPushButton::clicked, [this](){ app_.universe.addTestParticle(); reach_checkpoint_.valid = false; rebuild_object_lists(); refresh(); });
        connect(remove, &QPushButton::clicked, [this](){ app_.universe.removeSelected(); reach_checkpoint_.valid = false; rebuild_object_lists(); refresh(); });
        return box;
    }

    QGroupBox* build_selected_group() {
        auto* box = new QGroupBox("Selected Object / Burns / Diagnostics");
        auto* v = new QVBoxLayout(box);
        selected_info_ = new QLabel;
        selected_info_->setTextInteractionFlags(Qt::TextSelectableByMouse);
        selected_info_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
        v->addWidget(selected_info_, 1);
        auto* row = new QHBoxLayout;
        auto* burnP = new QPushButton("Apply Prograde Δv (B)");
        auto* burnR = new QPushButton("Apply Retrograde Δv (N)");
        row->addWidget(burnP); row->addWidget(burnR);
        v->addLayout(row);
        auto* impulse = spin(0.0, 1e6, app_.impulse_delta_v_m_s, 3);
        v->addWidget(new QLabel("manual sandbox Δv step (m/s)")); v->addWidget(impulse);
        auto* note = new QLabel("Manual sandbox buttons apply an immediate demonstration Δv to the selected spacecraft/test particle. Continuous thrust is intentionally not exposed here; use the Reachability controls for modeled burn arcs.");
        note->setWordWrap(true);
        v->addWidget(note);
        connect(burnP, &QPushButton::clicked, [this](){ app_.universe.applyImpulsiveBurnToSelected(app_.impulse_delta_v_m_s, true); refresh(); });
        connect(burnR, &QPushButton::clicked, [this](){ app_.universe.applyImpulsiveBurnToSelected(app_.impulse_delta_v_m_s, false); refresh(); });
        connect(impulse, qOverload<double>(&QDoubleSpinBox::valueChanged), [this](double v){ app_.impulse_delta_v_m_s = v; });
        return box;
    }

    QGroupBox* build_view_group() {
        auto* box = new QGroupBox("View");
        auto* f = new QFormLayout(box);
        auto* mpp = spin(1.0, 1e15, app_.meters_per_pixel, 3);
        auto* labels = new QCheckBox("labels"); labels->setChecked(app_.show_labels);
        auto* trails = new QCheckBox("orbit trails"); trails->setChecked(app_.show_trails);
        auto* stars = new QCheckBox("starry background"); stars->setChecked(app_.show_stars);
        auto* origin = new QCheckBox("origin/barycenter marker"); origin->setChecked(app_.show_origin);
        auto* trueSizes = new QCheckBox("true sizes"); trueSizes->setChecked(app_.draw_true_sizes);
        auto* centerSel = new QPushButton("Center on Selected");
        f->addRow("meters/pixel", mpp);
        f->addRow(labels); f->addRow(trails); f->addRow(stars); f->addRow(origin); f->addRow(trueSizes); f->addRow(centerSel);
        connect(mpp, qOverload<double>(&QDoubleSpinBox::valueChanged), [this](double v){ app_.meters_per_pixel = v; refresh(); });
        connect(labels, &QCheckBox::toggled, [this](bool v){ app_.show_labels = v; refresh(); });
        connect(trails, &QCheckBox::toggled, [this](bool v){ app_.show_trails = v; refresh(); });
        connect(stars, &QCheckBox::toggled, [this](bool v){ app_.show_stars = v; refresh(); });
        connect(origin, &QCheckBox::toggled, [this](bool v){ app_.show_origin = v; refresh(); });
        connect(trueSizes, &QCheckBox::toggled, [this](bool v){ app_.draw_true_sizes = v; refresh(); });
        connect(centerSel, &QPushButton::clicked, [this](){ if (auto* s = app_.universe.selected()) app_.camera_center_m = s->position() - app_.universe.barycenterPosition(); refresh(); });
        return box;
    }

    QWidget* build_reach_tab() {
        auto* root = new QWidget;
        auto* layout = new QVBoxLayout(root);
        auto* note = new QLabel("Trajectory-search view. Configure mission constraints and search augmentation in the dock. Results are returned as feasible solutions grouped into trajectory families.");
        note->setWordWrap(true);
        reach_view_ = make_view(SceneMode::Reachability);
        layout->addWidget(note);
        layout->addWidget(reach_view_, 1);
        return root;
    }

    QWidget* build_reach_controls_widget() {
        auto* controls = new QWidget;
        auto* controls_layout = new QVBoxLayout(controls);

        reach_source_combo_ = new NoWheelComboBox;
        target_body_combo_ = new NoWheelComboBox;
        target_velocity_ref_combo_ = new NoWheelComboBox;
        reach_frame_combo_ = new NoWheelComboBox;

        auto* start_box = new QGroupBox("1. Spawn rays near spacecraft");
        auto* start_form = new QFormLayout(start_box);
        tracer_count_ = new NoWheelSpinBox; tracer_count_->setRange(1, 500000); tracer_count_->setValue(12000);
        initial_set_combo_ = new NoWheelComboBox; initial_set_combo_->addItems({"Current spacecraft", "Full current orbit"}); initial_set_combo_->setCurrentIndex(0);
        initial_pos_sigma_km_ = spin(0.001, 1.0e7, 10.0, 3);
        initial_vel_sigma_ = spin(0.0, 1.0e5, 2.0, 3);
        initial_velocity_perturb_ = new QCheckBox("apply initial velocity perturbations"); initial_velocity_perturb_->setChecked(true);
        checkpoint_button_ = new QPushButton("Save reachability checkpoint from current sim");
        start_form->addRow("source spacecraft", reach_source_combo_);
        start_form->addRow(checkpoint_button_);
        start_form->addRow("initial reference", initial_set_combo_);
        start_form->addRow("ray count", tracer_count_);
        start_form->addRow("radial/along spread km", initial_pos_sigma_km_);
        start_form->addRow(initial_velocity_perturb_);
        start_form->addRow("velocity spread m/s", initial_vel_sigma_);
        auto* spawn_note = new QLabel("Rays start from the selected spacecraft state or from samples around its current orbit. Position perturbations are radial/along-track; velocity perturbations are optional.");
        spawn_note->setWordWrap(true);
        start_form->addRow(spawn_note);

        auto* target_box = new QGroupBox("2. Target and coordinate frame");
        auto* target_form = new QFormLayout(target_box);
        auto* useSelectedTarget = new QPushButton("Load target from selected body");
        target_x_km_ = spin(-1e12, 1e12, 0.0, 2);
        target_y_km_ = spin(-1e12, 1e12, 0.0, 2);
        target_vx_ = spin(-1e6, 1e6, 0.0, 2);
        target_vy_ = spin(-1e6, 1e6, 0.0, 2);
        target_pos_tol_km_ = spin(1.0, 1e9, 50000.0, 2);
        target_vel_tol_ = spin(0.1, 1e6, 1500.0, 2);
        max_time_days_ = spin(0.001, 10000.0, 5.5, 4);
        max_dv_ = spin(0.0, 1e7, 3250.0, 2);
        min_alt_km_ = spin(-1e6, 1e9, 120.0, 2);
        post_arrival_hours_ = spin(0.0, 240.0, 6.0, 2);
        require_velocity_ = new QCheckBox("require arrival velocity window");
        require_velocity_->setChecked(true);
        target_form->addRow("target body", target_body_combo_);
        target_form->addRow(useSelectedTarget);
        target_form->addRow("target x km", target_x_km_);
        target_form->addRow("target y km", target_y_km_);
        target_form->addRow("coordinate frame", reach_frame_combo_);
        target_form->addRow("arrival velocity frame", target_velocity_ref_combo_);
        target_form->addRow("target vx m/s", target_vx_);
        target_form->addRow("target vy m/s", target_vy_);
        target_form->addRow("position tolerance km", target_pos_tol_km_);
        target_form->addRow(require_velocity_);
        target_form->addRow("velocity tolerance m/s", target_vel_tol_);
        target_form->addRow("search max time days", max_time_days_);
        target_form->addRow("max tracer Δv m/s", max_dv_);
        target_form->addRow("min altitude / atmosphere guard km", min_alt_km_);
        target_form->addRow("post-arrival analysis h", post_arrival_hours_);
        auto* frame_note = new QLabel("Coordinate frame controls how target x/y are interpreted and how phase diagnostics are displayed. With frame=Target and target=Moon, target x/y should show 0,0 while the internal inertial Moon position still moves correctly.");
        frame_note->setWordWrap(true);
        target_form->addRow(frame_note);

        auto* prop_box = new QGroupBox("3. Tracer propulsion");
        auto* prop_layout = new QVBoxLayout(prop_box);
        auto* prop_form = new QFormLayout;
        control_mode_combo_ = new NoWheelComboBox;
        control_mode_combo_->addItems({"No thrust / ballistic rays", "Random high-thrust finite burns", "Full continuous thrust"});
        control_mode_combo_->setCurrentIndex(1);
        prop_form->addRow("thrust mode", control_mode_combo_);
        orbital_energy_combo_ = new NoWheelComboBox;
        orbital_energy_combo_->addItems({"None: random timing", "Orbital-energy biased: peri/apo/deep-well favored", "Orbital-energy only: peri/apo/deep-well windows"});
        orbital_energy_combo_->setCurrentIndex(1);
        prop_form->addRow("burn timing", orbital_energy_combo_);
        prograde_retrograde_only_ = new QCheckBox("prograde/retrograde-only burn directions");
        prograde_retrograde_only_->setChecked(true);
        prop_form->addRow(prograde_retrograde_only_);
        oberth_ = new QCheckBox("legacy Oberth-aware alias");
        oberth_->setChecked(true);
        oberth_->setVisible(false);
        prop_layout->addLayout(prop_form);

        impulse_settings_box_ = new QGroupBox("Random high-thrust burn settings");
        auto* impulse_form = new QFormLayout(impulse_settings_box_);
        max_impulse_ = spin(0.0, 1e5, 3250.0, 2);
        burn_probability_ = spin(0.0, 1.0, 0.008, 4);
        high_impulse_accel_ = spin(0.001, 100.0, 8.0, 4);
        high_impulse_min_s_ = spin(1.0, 1.0e5, 15.0, 2);
        high_impulse_max_s_ = spin(1.0, 1.0e5, 420.0, 2);
        impulse_form->addRow("max Δv spent by one burn m/s", max_impulse_);
        impulse_form->addRow("start chance per search step", burn_probability_);
        impulse_form->addRow("finite-burn acceleration m/s²", high_impulse_accel_);
        impulse_form->addRow("min burn duration s", high_impulse_min_s_);
        impulse_form->addRow("max burn duration s", high_impulse_max_s_);
        prop_layout->addWidget(impulse_settings_box_);

        thrust_settings_box_ = new QGroupBox("Full continuous thrust settings");
        auto* thrust_form = new QFormLayout(thrust_settings_box_);
        thrust_arc_mode_combo_ = new NoWheelComboBox;
        thrust_arc_mode_combo_->addItems({"Full continuous"});
        thrust_arc_mode_combo_->setCurrentIndex(0);
        continuous_accel_ = spin(0.0, 10.0, 0.003, 6);
        thrust_probability_ = spin(0.0, 1.0, 1.0, 4);
        thrust_probability_->setVisible(false);
        hold_s_ = spin(1.0, 1.0e7, 1800.0, 2);
        hold_s_->setVisible(false);
        thrust_form->addRow("continuous accel m/s²", continuous_accel_);
        auto* cont_note = new QLabel("Full continuous means thrust is active for the whole ray until Δv/fuel is exhausted. Direction is still prograde/retrograde/random according to the burn-direction option.");
        cont_note->setWordWrap(true);
        thrust_form->addRow(cont_note);
        prop_layout->addWidget(thrust_settings_box_);
        auto* prop_note = new QLabel("Orbital-energy timing means useful prograde/retrograde burns near periapsis/deep wells plus apoapsis burns for changing periapsis/recircularizing. These options apply to all burn modes. If pro/retro-only is off, those families may not be sampled because directions are random.");
        prop_note->setWordWrap(true);
        prop_layout->addWidget(prop_note);

        auto* search_box = new QGroupBox("4. Search behavior");
        auto* search_form = new QFormLayout(search_box);
        ray_dt_s_ = spin(1.0, 86400.0, app_.dt_s, 2);
        live_stride_ = new NoWheelSpinBox; live_stride_->setRange(1, 1000); live_stride_->setValue(3);
        offline_search_ = new QCheckBox("compute first, then display/play results"); offline_search_->setChecked(false);
        max_live_draw_ = new NoWheelSpinBox; max_live_draw_->setRange(100, 200000); max_live_draw_->setValue(12000);
        max_pruned_draw_ = new NoWheelSpinBox; max_pruned_draw_->setRange(0, 200000); max_pruned_draw_->setValue(0);
        show_live_ = new QCheckBox("show live rays"); show_live_->setChecked(true);
        show_pruned_ = new QCheckBox("show stopped/pruned rays"); show_pruned_->setChecked(false);
        show_routes_ = new QCheckBox("show target-hit routes"); show_routes_->setChecked(true);
        show_all_routes_ = new QCheckBox("show all top routes"); show_all_routes_->setChecked(true);
        search_form->addRow("ray output dt s", ray_dt_s_);
        search_form->addRow(offline_search_);
        search_form->addRow("live GUI update stride", live_stride_);
        search_form->addRow("max live points drawn", max_live_draw_);
        search_form->addRow("max stopped points drawn", max_pruned_draw_);
        search_form->addRow(show_live_);
        search_form->addRow(show_pruned_);
        search_form->addRow(show_routes_);
        search_form->addRow(show_all_routes_);
        auto* search_note = new QLabel("Ray output dt controls recorded ray samples and callback cadence; physics is internally substepped for stability. Offline mode computes with low internal steps and then animates smoothly from saved samples.");
        search_note->setWordWrap(true);
        search_form->addRow(search_note);

        auto* action_box = new QGroupBox("Run");
        auto* action_layout = new QHBoxLayout(action_box);
        auto* run = new QPushButton("Run Ray Search");
        stop_search_button_ = new QPushButton("Stop Search");
        auto* clear = new QPushButton("Clear Search");
        stop_search_button_->setEnabled(false);
        action_layout->addWidget(run);
        action_layout->addWidget(stop_search_button_);
        action_layout->addWidget(clear);
        action_layout->addStretch();

        controls_layout->addWidget(start_box);
        controls_layout->addWidget(target_box);
        controls_layout->addWidget(prop_box);
        controls_layout->addWidget(search_box);
        controls_layout->addWidget(action_box);
        controls_layout->addStretch();

        auto refreshToggles = [this](){ sync_reach_toggles(); sync_diagnostics(); refresh(); };
        connect(checkpoint_button_, &QPushButton::clicked, [this](){ save_reachability_checkpoint(); });
        connect(useSelectedTarget, &QPushButton::clicked, [this](){ set_target_from_combo(); sync_diagnostics(); });
        connect(target_body_combo_, qOverload<int>(&QComboBox::currentIndexChanged), [this](int){ rebuild_frame_combo(true); set_target_from_combo(); });
        connect(target_velocity_ref_combo_, qOverload<int>(&QComboBox::currentIndexChanged), [this](int){ set_target_from_combo(); });
        connect(reach_frame_combo_, qOverload<int>(&QComboBox::currentIndexChanged), [this](int){ set_target_from_combo(); });
        connect(initial_velocity_perturb_, &QCheckBox::toggled, [this](bool){ sync_propulsion_controls(); });
        connect(control_mode_combo_, qOverload<int>(&QComboBox::currentIndexChanged), [this](int){ sync_propulsion_controls(); });
        if (thrust_arc_mode_combo_) connect(thrust_arc_mode_combo_, qOverload<int>(&QComboBox::currentIndexChanged), [this](int){ sync_propulsion_controls(); });
        if (orbital_energy_combo_) connect(orbital_energy_combo_, qOverload<int>(&QComboBox::currentIndexChanged), [this](int){ sync_propulsion_controls(); });
        connect(run, &QPushButton::clicked, [this](){ run_reachability(); });
        connect(stop_search_button_, &QPushButton::clicked, [this](){ request_stop_search(false); });
        connect(clear, &QPushButton::clicked, [this](){ clear_reachability_search(); });
        connect(show_live_, &QCheckBox::toggled, refreshToggles);
        connect(show_pruned_, &QCheckBox::toggled, refreshToggles);
        connect(show_routes_, &QCheckBox::toggled, refreshToggles);
        connect(show_all_routes_, &QCheckBox::toggled, refreshToggles);
        sync_propulsion_controls();
        return controls;
    }

    void sync_propulsion_controls() {
        const int mode = control_mode_combo_ ? control_mode_combo_->currentIndex() : 1;
        const bool ballistic = (mode == 0);
        const bool highImpulse = (mode == 1);
        const bool finiteOrContinuous = (mode == 2);
        const bool fullContinuous = (mode == 2);
        if (impulse_settings_box_) impulse_settings_box_->setVisible(highImpulse);
        if (thrust_settings_box_) thrust_settings_box_->setVisible(finiteOrContinuous);
        if (orbital_energy_combo_) orbital_energy_combo_->setVisible(!ballistic);
        if (prograde_retrograde_only_) prograde_retrograde_only_->setVisible(!ballistic);
        if (oberth_) oberth_->setVisible(false);
        if (thrust_probability_) thrust_probability_->setEnabled(finiteOrContinuous && !fullContinuous);
        if (hold_s_) hold_s_->setEnabled(finiteOrContinuous);
        if (initial_velocity_perturb_) initial_velocity_perturb_->setVisible(true);
        if (initial_pos_sigma_km_ && ballistic && initial_pos_sigma_km_->value() <= 0.0) initial_pos_sigma_km_->setValue(10.0);
        if (initial_velocity_perturb_ && ballistic && !initial_velocity_perturb_->isChecked()) {
            // Ballistic rays need perturbations or every ray is identical.
            initial_velocity_perturb_->setChecked(true);
        }
    }

    void request_stop_search(bool clear_after) {
        reach_cancel_requested_ = true;
        clear_after_cancel_ = clear_after_cancel_ || clear_after;
        if (stop_search_button_) stop_search_button_->setEnabled(false);
        append_log(clear_after ? "Stopping and clearing current ray search..." : "Stopping current ray search...");
    }

    void clear_reachability_search() {
        if (reach_search_running_) {
            request_stop_search(true);
            reach_ = {};
            live_ = {};
            update_routes_table();
            sync_diagnostics();
            refresh_views_only();
            return;
        }
        reach_ = {};
        live_ = {};
        playback_route_ = -1;
        route_playing_ = false;
        play_all_routes_ = false;
        selected_route_indices_.clear();
        update_routes_table();
        if (tabs_) tabs_->setCurrentIndex(1);
        sync_route_playback();
        sync_diagnostics();
        refresh();
    }

    void build_reachability_dock() {
        auto* dock = new QDockWidget("Trajectory Search Controls", this);
        dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea | Qt::BottomDockWidgetArea);
        auto* scroll = new QScrollArea;
        scroll->setWidgetResizable(true);
        scroll->setWidget(build_reach_controls_widget());
        dock->setWidget(scroll);
        addDockWidget(Qt::LeftDockWidgetArea, dock);
    }

    QWidget* build_diagnostics_tab() {
        auto* root = new QWidget;
        auto* layout = new QVBoxLayout(root);
        auto* note = new QLabel("Use the dockable Diagnostics Controls panel to choose ranked-route, live-tracer-preview, or selected-object diagnostics. Resize this tab to expand field of view; plots keep aspect/scale instead of stretching the simulation world.");
        note->setWordWrap(true);
        diag_plot_ = new DiagnosticPlotWidget;
        diag_plot_->app = &app_;
        diag_plot_->reach = &reach_;
        diag_plot_->live = &live_;
        diag_plot_->problem = have_last_reach_problem_ ? &last_reach_problem_ : nullptr;
        layout->addWidget(note);
        layout->addWidget(diag_plot_, 1);
        return root;
    }

    void build_main_toolbar() {
        auto* tb = addToolBar("Main");
        tb->setMovable(false);
        auto* play = tb->addAction("Play/Pause");
        auto* step = tb->addAction("Step");
        auto* run = tb->addAction("Run Reachability");
        auto* routes = tb->addAction("Routes");
        auto* diag = tb->addAction("Diagnostics");
        connect(play, &QAction::triggered, [this](){ app_.universe.paused = !app_.universe.paused; app_.paused = app_.universe.paused; refresh(); });
        connect(step, &QAction::triggered, [this](){ app_.universe.propagate(app_.dt_s, app_.method); refresh(); });
        connect(run, &QAction::triggered, [this](){ tabs_->setCurrentIndex(1); run_reachability(); });
        connect(routes, &QAction::triggered, [this](){ tabs_->setCurrentIndex(3); });
        connect(diag, &QAction::triggered, [this](){ tabs_->setCurrentIndex(4); if (diag_plot_) diag_plot_->update(); });
    }

    void build_diagnostics_dock() {
        auto* dock = new QDockWidget("Diagnostics Controls", this);
        dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea | Qt::BottomDockWidgetArea);
        auto* w = new QWidget;
        auto* f = new QFormLayout(w);
        diag_source_combo_ = new NoWheelComboBox;
        diag_source_combo_->addItems({"selected ranked route", "live tracer preview", "selected spacecraft/object"});
        diag_ref_combo_ = new NoWheelComboBox;
        diag_live_preview_ = new NoWheelSpinBox; diag_live_preview_->setRange(0, 1000); diag_live_preview_->setValue(0);
        diag_phase_grid_ = new QCheckBox("overlay sparse 4D grid cells on phase plots"); diag_phase_grid_->setChecked(true);
        diag_live_cloud_ = new QCheckBox("overlay live tracer cloud on phase plots"); diag_live_cloud_->setChecked(true);
        auto* update = new QPushButton("Update diagnostics");
        f->addRow("source", diag_source_combo_);
        f->addRow("reference body", diag_ref_combo_);
        f->addRow("live preview #", diag_live_preview_);
        f->addRow(diag_phase_grid_);
        f->addRow(diag_live_cloud_);
        f->addRow(update);
        f->addRow(new QLabel("Phase-space visuals are 2D slices of the sparse 4D cells: x-vx and r-vr. They are not a dense 4D probability-PDE solver."));
        dock->setWidget(w);
        addDockWidget(Qt::RightDockWidgetArea, dock);
        auto updateFn = [this](){ sync_diagnostics(); };
        connect(update, &QPushButton::clicked, updateFn);
        connect(diag_source_combo_, qOverload<int>(&QComboBox::currentIndexChanged), updateFn);
        connect(diag_ref_combo_, qOverload<int>(&QComboBox::currentIndexChanged), updateFn);
        connect(diag_live_preview_, qOverload<int>(&QSpinBox::valueChanged), updateFn);
        connect(diag_phase_grid_, &QCheckBox::toggled, updateFn);
        connect(diag_live_cloud_, &QCheckBox::toggled, updateFn);
        rebuild_diagnostic_reference_combo();
    }

    QWidget* build_routes_tab() {
        auto* root = new QWidget;
        auto* layout = new QVBoxLayout(root);
        auto* row = new QHBoxLayout;
        auto* observe = new QPushButton("Observe Selected Route");
        auto* play = new QPushButton("Play/Pause Selected Route");
        auto* playAll = new QPushButton("Play All Successful Routes");
        auto* explore = new QPushButton("Explore Nearby Selected Route");
        auto* reset = new QPushButton("Reset Route Playback");
        row->addWidget(observe); row->addWidget(play); row->addWidget(playAll); row->addWidget(explore); row->addWidget(reset); row->addStretch();
        route_table_ = new QTableWidget;
        route_table_->setColumnCount(15);
        route_table_->setHorizontalHeaderLabels({"rank", "id", "score", "class", "hit t d", "closest target km", "arrival rel v", "final miss km", "final rel v", "Δv", "prop kg", "TOF d", "burns", "min body alt km", "events"});
        route_table_->horizontalHeader()->setStretchLastSection(true);
        route_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
        route_table_->setSelectionMode(QAbstractItemView::ExtendedSelection);
        route_table_->setSortingEnabled(true);
        log_ = new QTextEdit; log_->setReadOnly(true);
        layout->addLayout(row); layout->addWidget(route_table_, 3); layout->addWidget(log_, 1);
        connect(observe, &QPushButton::clicked, [this](){ observe_selected_route(); });
        connect(play, &QPushButton::clicked, [this](){
            selected_route_indices_ = selected_route_indices_from_table();
            if (selected_route_indices_.empty() && playback_route_ >= 0) selected_route_indices_.push_back(playback_route_);
            if (!selected_route_indices_.empty()) playback_route_ = selected_route_indices_.front();
            if (tabs_) tabs_->setCurrentIndex(1);
            play_all_routes_ = selected_route_indices_.size() > 1;
            route_playing_ = !route_playing_;
            sync_route_playback(); refresh();
        });
        connect(playAll, &QPushButton::clicked, [this](){ if (!reach_.ranked_paths.empty()) { selected_route_indices_.clear(); if (tabs_) tabs_->setCurrentIndex(1); play_all_routes_ = true; route_playing_ = !route_playing_; playback_route_ = -1; sync_route_playback(); refresh(); } });
        connect(explore, &QPushButton::clicked, [this](){ explore_nearby_selected_route(); });
        connect(reset, &QPushButton::clicked, [this](){ playback_time_s_ = 0.0; route_playing_ = false; play_all_routes_ = false; sync_route_playback(); refresh(); });
        connect(route_table_, &QTableWidget::cellClicked, [this](int row, int){
            playback_route_ = route_index_for_table_row(row);
            selected_route_indices_ = selected_route_indices_from_table();
            play_all_routes_ = selected_route_indices_.size() > 1;
            sync_route_playback(); sync_diagnostics(); refresh();
        });
        append_log("Phase 3 merge UI initialized. Original Phase 1 sandbox features are preserved in Qt layout.");
        return root;
    }

    void load_earth_moon() {
        loadEarthMoonPreset(app_.universe);
        if (app_.universe.objects().size() > 2) app_.universe.selectIndex(2);
        app_.camera_center_m = {0.0, 0.0};
        app_.meters_per_pixel = 1.0e6;
        app_.dt_s = 60.0;
        app_.steps_per_frame = 10;
        app_.paused = app_.universe.paused;
    }

    void load_selected_preset() {
        const int idx = preset_combo_ ? preset_combo_->currentIndex() : 1;
        if (idx == 0) { loadBlankPreset(app_.universe); app_.camera_center_m = {0,0}; app_.meters_per_pixel = 1.0e7; app_.dt_s = 60; app_.steps_per_frame = 1; }
        if (idx == 1) load_earth_moon();
        if (idx == 2) { loadSolarSystemPreset(app_.universe); app_.camera_center_m = {0,0}; app_.meters_per_pixel = 2.0e9; app_.dt_s = 300; app_.steps_per_frame = 20; }
        reach_checkpoint_.valid = false;
        rebuild_object_lists();
        append_log("Loaded preset. Reachability checkpoint cleared.");
        refresh();
    }

    void tick() {
        if (!app_.universe.paused) {
            for (int i = 0; i < app_.steps_per_frame; ++i) app_.universe.propagate(app_.dt_s, app_.method);
        }
        if (route_playing_ && !reach_.ranked_paths.empty()) {
            playback_time_s_ += app_.dt_s * app_.steps_per_frame * 8.0;
            double max_t = 0.0;
            if (play_all_routes_) {
                if (!selected_route_indices_.empty()) {
                    for (int idx : selected_route_indices_) if (idx >= 0 && idx < static_cast<int>(reach_.ranked_paths.size()) && !reach_.ranked_paths[static_cast<std::size_t>(idx)].samples.empty()) max_t = std::max(max_t, reach_.ranked_paths[static_cast<std::size_t>(idx)].samples.back().time_s);
                } else {
                    for (const auto& r : reach_.ranked_paths) if (!r.samples.empty()) max_t = std::max(max_t, r.samples.back().time_s);
                }
            } else if (playback_route_ >= 0 && playback_route_ < static_cast<int>(reach_.ranked_paths.size())) {
                const auto& r = reach_.ranked_paths[static_cast<std::size_t>(playback_route_)];
                if (!r.samples.empty()) max_t = r.samples.back().time_s;
            }
            if (max_t > 0.0 && playback_time_s_ > max_t) playback_time_s_ = 0.0;
            sync_route_playback();
        }
        update_selected_info();
        refresh_views_only();
    }

    void refresh() {
        update_selected_info();
        refresh_views_only();
    }

    void refresh_views_only() {
        if (sandbox_view_) sandbox_view_->update();
        if (reach_view_) reach_view_->update();
        if (diag_plot_) diag_plot_->update();
    }

    void refresh_selected_only() {
        rebuild_object_lists(false);
        update_selected_info();
        refresh_views_only();
    }

    void rebuild_diagnostic_reference_combo() {
        if (!diag_ref_combo_) return;
        const int old = diag_ref_combo_->currentData().toInt();
        diag_ref_combo_->blockSignals(true);
        diag_ref_combo_->clear();
        diag_ref_combo_->addItem("All bodies / inertial total", -1);
        if (have_last_reach_problem_) {
            for (int i = 0; i < static_cast<int>(last_reach_problem_.bodies.size()); ++i) {
                diag_ref_combo_->addItem(QString::fromStdString(last_reach_problem_.bodies[i].name), i);
            }
        } else {
            for (int i = 0; i < static_cast<int>(app_.universe.objects().size()); ++i) {
                const auto& obj = *app_.universe.objects()[i];
                if (obj.gravitationalParameter() > 0.0 || obj.isGravityEnabled()) diag_ref_combo_->addItem(QString::fromStdString(obj.name()), i);
            }
        }
        const int idx = diag_ref_combo_->findData(old);
        if (idx >= 0) diag_ref_combo_->setCurrentIndex(idx);
        diag_ref_combo_->blockSignals(false);
    }

    void sync_diagnostics() {
        if (!diag_plot_) return;
        diag_plot_->app = &app_;
        diag_plot_->reach = &reach_;
        diag_plot_->live = &live_;
        diag_plot_->problem = have_last_reach_problem_ ? &last_reach_problem_ : nullptr;
        diag_plot_->route_index = route_table_ ? route_index_for_table_row(route_table_->currentRow()) : playback_route_;
        if (diag_plot_->route_index < 0) diag_plot_->route_index = playback_route_;
        diag_plot_->source_mode = diag_source_combo_ ? diag_source_combo_->currentIndex() : 0;
        if (diag_live_preview_) {
            const int maxPrev = live_.live_path_previews.empty() ? 0 : static_cast<int>(live_.live_path_previews.size() - 1);
            diag_live_preview_->setMaximum(std::max(0, maxPrev));
        }
        diag_plot_->live_preview_index = diag_live_preview_ ? diag_live_preview_->value() : 0;
        diag_plot_->reference_body_index = diag_ref_combo_ ? diag_ref_combo_->currentData().toInt() : -1;
        diag_plot_->show_phase_grid_cloud = diag_phase_grid_ ? diag_phase_grid_->isChecked() : true;
        diag_plot_->show_live_cloud = diag_live_cloud_ ? diag_live_cloud_->isChecked() : true;
        diag_plot_->update();
    }

    void rebuild_object_lists(bool preserve = true) {
        const int current = app_.universe.selectedIndex();
        const int old_target = target_body_combo_ ? target_body_combo_->currentData().toInt() : -9999;
        const int old_vel_ref = target_velocity_ref_combo_ ? target_velocity_ref_combo_->currentData().toInt() : -9999;
        auto fill = [&](QComboBox* c, bool include_none) {
            if (!c) return;
            c->blockSignals(true); c->clear();
            if (include_none) c->addItem("Inertial / none", -1);
            for (int i = 0; i < static_cast<int>(app_.universe.objects().size()); ++i) c->addItem(QString::fromStdString(app_.universe.objects()[i]->name()), i);
            c->blockSignals(false);
        };
        fill(selected_combo_, false);
        fill(target_body_combo_, false);
        fill(flyby_body_combo_, false);
        fill(reach_source_combo_, false);
        fill(target_velocity_ref_combo_, true);
        if (target_velocity_ref_combo_) {
            target_velocity_ref_combo_->blockSignals(true);
            target_velocity_ref_combo_->insertItem(1, "Target", -2);
            target_velocity_ref_combo_->blockSignals(false);
        }
        fill(phase_frame_primary_combo_, true);
        fill(phase_frame_secondary_combo_, true);
        rebuild_frame_combo(true);
        if (target_body_combo_) {
            const int idx = target_body_combo_->findData(old_target);
            if (idx >= 0) target_body_combo_->setCurrentIndex(idx);
            else if (target_body_combo_->count() > 1) target_body_combo_->setCurrentIndex(1);
        }
        if (target_velocity_ref_combo_) {
            const int idx = target_velocity_ref_combo_->findData(old_vel_ref);
            if (idx >= 0) target_velocity_ref_combo_->setCurrentIndex(idx);
            else { const int targetIdx = target_velocity_ref_combo_->findData(-2); if (targetIdx >= 0) target_velocity_ref_combo_->setCurrentIndex(targetIdx); }
        }
        if (selected_combo_ && preserve && current >= 0) selected_combo_->setCurrentIndex(current);
        if (reach_source_combo_ && preserve && current >= 0) reach_source_combo_->setCurrentIndex(current);
        rebuild_diagnostic_reference_combo();
        sync_diagnostics();
    }

    void rebuild_frame_combo(bool preserve = true) {
        if (!reach_frame_combo_) return;
        const int old_data = reach_frame_combo_->currentData().toInt();
        reach_frame_combo_->blockSignals(true);
        reach_frame_combo_->clear();
        reach_frame_combo_->addItem("Inertial", -1);
        reach_frame_combo_->addItem("Target", -2);
        for (int i = 0; i < static_cast<int>(app_.universe.objects().size()); ++i) {
            reach_frame_combo_->addItem(QString::fromStdString(app_.universe.objects()[i]->name()), i);
        }
        if (preserve) {
            const int idx = reach_frame_combo_->findData(old_data);
            if (idx >= 0) reach_frame_combo_->setCurrentIndex(idx);
            else reach_frame_combo_->setCurrentIndex(0);
        } else if (reach_frame_combo_->count() > 1) {
            reach_frame_combo_->setCurrentIndex(1); // Target
        }
        reach_frame_combo_->blockSignals(false);
    }

    int selected_target_body_index() const {
        if (target_body_combo_ && target_body_combo_->currentIndex() >= 0) {
            const int idx = target_body_combo_->currentData().toInt();
            if (idx >= 0 && idx < static_cast<int>(app_.universe.objects().size())) return idx;
        }
        return -1;
    }

    int selected_pruning_frame_body_index() const {
        if (!reach_frame_combo_ || reach_frame_combo_->currentIndex() < 0) return -1;
        const int data = reach_frame_combo_->currentData().toInt();
        if (data == -2) return selected_target_body_index();
        if (data >= 0 && data < static_cast<int>(app_.universe.objects().size())) return data;
        return -1;
    }

    void update_selected_info() {
        if (!selected_info_) return;
        const SpaceObject* obj = app_.universe.selected();
        if (!obj) { selected_info_->setText("No object selected."); return; }
        std::ostringstream ss;
        ss << std::setprecision(5);
        ss << "Name: " << obj->name() << "\n";
        ss << "Type: " << objectKindName(obj->kind()) << "\n";
        ss << "r = [" << obj->position().x << ", " << obj->position().y << "] m\n";
        ss << "v = [" << obj->velocity().x << ", " << obj->velocity().y << "] m/s\n";
        ss << "speed = " << norm(obj->velocity()) << " m/s\n";
        ss << "mass = " << obj->massKg() << " kg, radius = " << obj->radiusM() << " m\n";
        ss << "dynamic=" << obj->isDynamic() << ", gravity source=" << obj->isGravityEnabled() << ", affected=" << obj->isAffectedByGravity() << "\n";
        const int idx = app_.universe.selectedIndex();
        const int ref = app_.universe.strongestGravitySourceIndexFor(idx);
        if (ref >= 0 && ref < static_cast<int>(app_.universe.objects().size())) {
            const auto& body = *app_.universe.objects()[ref];
            const Vec2 relR = obj->position() - body.position();
            const Vec2 relV = obj->velocity() - body.velocity();
            State2D rel{relR, relV, obj->massKg()};
            const double mu = body.gravitationalParameter();
            const auto elems = elements_from_state(mu, rel);
            ss << "\nRelative to strongest gravity source: " << body.name() << "\n";
            ss << "relative speed = " << norm(relV) << " m/s\n";
            ss << "specific energy = " << specific_energy(mu, rel) << " J/kg\n";
            ss << "h_z = " << specific_angular_momentum_2d(rel) << " m^2/s\n";
            ss << "a = " << elems.semi_major_axis_m << " m\n";
            ss << "e = " << elems.eccentricity << "\n";
            ss << "periapsis = " << elems.periapsis_m << " m\n";
            ss << "apoapsis = " << elems.apoapsis_m << " m\n";
            ss << "true anomaly = " << elems.true_anomaly_rad << " rad\n";
            if (elems.semi_major_axis_m > 0.0 && elems.eccentricity < 1.0) ss << "period = " << orbital_period(mu, elems.semi_major_axis_m) << " s\n";
        }
        selected_info_->setText(QString::fromStdString(ss.str()));
        if (selected_combo_ && selected_combo_->count() != static_cast<int>(app_.universe.objects().size())) rebuild_object_lists(false);
    }

    int selected_position_frame_body_index() const {
        if (!reach_frame_combo_ || reach_frame_combo_->currentIndex() < 0) return -1;
        const int data = reach_frame_combo_->currentData().toInt();
        if (data == -2) return selected_target_body_index();
        if (data >= 0 && data < static_cast<int>(app_.universe.objects().size())) return data;
        return -1;
    }

    void set_target_from_combo() {
        if (!target_body_combo_ || target_body_combo_->currentIndex() < 0) return;
        const int idx = target_body_combo_->currentData().toInt();
        if (idx < 0 || idx >= static_cast<int>(app_.universe.objects().size())) return;
        const auto& obj = *app_.universe.objects()[idx];

        Vec2 r = obj.position();
        const int pos_ref = selected_position_frame_body_index();
        if (pos_ref >= 0 && pos_ref < static_cast<int>(app_.universe.objects().size())) {
            r -= app_.universe.objects()[pos_ref]->position();
        }
        target_x_km_->setValue(r.x / 1000.0);
        target_y_km_->setValue(r.y / 1000.0);

        Vec2 v = obj.velocity();
        if (target_velocity_ref_combo_ && target_velocity_ref_combo_->currentIndex() >= 0) {
            int ref = target_velocity_ref_combo_->currentData().toInt();
            if (ref == -2) ref = selected_target_body_index();
            if (ref >= 0 && ref < static_cast<int>(app_.universe.objects().size())) v -= app_.universe.objects()[ref]->velocity();
        }
        target_vx_->setValue(v.x);
        target_vy_->setValue(v.y);
    }

    int selected_reach_source() const {
        if (reach_source_combo_ && reach_source_combo_->currentIndex() >= 0) {
            const int idx = reach_source_combo_->currentData().toInt();
            if (idx >= 0 && idx < static_cast<int>(app_.universe.objects().size())) {
                const auto& obj = *app_.universe.objects()[idx];
                if (obj.kind() == SpaceObjectKind::SpaceCraft || obj.kind() == SpaceObjectKind::TestParticle) return idx;
            }
        }
        const int selected = app_.universe.selectedIndex();
        if (selected >= 0) {
            const auto& obj = *app_.universe.objects()[selected];
            if (obj.kind() == SpaceObjectKind::SpaceCraft || obj.kind() == SpaceObjectKind::TestParticle) return selected;
        }
        for (int i = 0; i < static_cast<int>(app_.universe.objects().size()); ++i) {
            const auto& obj = *app_.universe.objects()[i];
            if (obj.kind() == SpaceObjectKind::SpaceCraft || obj.kind() == SpaceObjectKind::TestParticle) return i;
        }
        return -1;
    }

    std::vector<State2D> capture_universe_states() const {
        std::vector<State2D> states;
        states.reserve(app_.universe.objects().size());
        for (const auto& obj : app_.universe.objects()) states.push_back({obj->position(), obj->velocity(), obj->massKg()});
        return states;
    }

    void apply_universe_states(const std::vector<State2D>& states) {
        const int n = std::min<int>(static_cast<int>(states.size()), static_cast<int>(app_.universe.objects().size()));
        for (int i = 0; i < n; ++i) {
            app_.universe.objects()[i]->setPosition(states[static_cast<std::size_t>(i)].r_m);
            app_.universe.objects()[i]->setVelocity(states[static_cast<std::size_t>(i)].v_m_s);
        }
    }

    void save_reachability_checkpoint() {
        reach_checkpoint_.valid = true;
        reach_checkpoint_.sim_time_s = app_.universe.timeS();
        reach_checkpoint_.selected_index = app_.universe.selectedIndex();
        reach_checkpoint_.states = capture_universe_states();
        append_log(QString("Saved reachability checkpoint at sandbox t=%1 days. Fresh ray searches and route playback start from this checkpoint until you save a new one.")
            .arg(reach_checkpoint_.sim_time_s / DAY, 0, 'f', 4));
    }

    bool checkpoint_compatible() const {
        return reach_checkpoint_.valid && reach_checkpoint_.states.size() == app_.universe.objects().size();
    }

    ReachabilityProblem2D make_reachability_problem_from_current_or_checkpoint(int sc) {
        if (!checkpoint_compatible()) return make_reachability_problem_from_universe(app_.universe, sc);
        const auto live_states = capture_universe_states();
        apply_universe_states(reach_checkpoint_.states);
        ReachabilityProblem2D p = make_reachability_problem_from_universe(app_.universe, sc);
        apply_universe_states(live_states);
        return p;
    }

    int route_index_for_table_row(int row) const {
        if (!route_table_ || row < 0) return -1;
        auto* item = route_table_->item(row, 0);
        if (!item) return -1;
        bool ok = false;
        const int idx = item->data(Qt::UserRole).toInt(&ok);
        return ok ? idx : row;
    }

    std::vector<int> selected_route_indices_from_table() const {
        std::vector<int> out;
        if (!route_table_) return out;
        for (const auto& idx : route_table_->selectionModel()->selectedRows()) {
            const int route = route_index_for_table_row(idx.row());
            if (route >= 0 && route < static_cast<int>(reach_.ranked_paths.size())) out.push_back(route);
        }
        std::sort(out.begin(), out.end());
        out.erase(std::unique(out.begin(), out.end()), out.end());
        return out;
    }

    ReachRankMetric2D metric_from_combo(const QComboBox* c) const {
        const int i = c ? c->currentIndex() : 0;
        switch (i) {
            case 0: return ReachRankMetric2D::MissDistance;
            case 1: return ReachRankMetric2D::ArrivalRelativeSpeed;
            case 2: return ReachRankMetric2D::DeltaVUsed;
            case 3: return ReachRankMetric2D::PropellantUsed;
            case 4: return ReachRankMetric2D::TimeOfFlight;
            case 5: return ReachRankMetric2D::BurnCount;
            case 6: return ReachRankMetric2D::FlybyCount;
            case 7: return ReachRankMetric2D::CloseApproachCount;
            case 8: return ReachRankMetric2D::TemporaryCaptureCount;
            case 9: return ReachRankMetric2D::GatewayRegionCount;
            default: return ReachRankMetric2D::MissDistance;
        }
    }

    void run_reachability() {
        if (reach_search_running_) { append_log("Ray search is already running. Press Stop Search first."); return; }
        const int sc = selected_reach_source();
        if (sc < 0) { append_log("Reachability: select or create a SpaceCraft/TestParticle first."); return; }

        ReachabilitySearchConfig2D cfg;
        cfg.initial_tracers = static_cast<std::size_t>(tracer_count_ ? tracer_count_->value() : 6000);
        cfg.dt_s = ray_dt_s_ ? ray_dt_s_->value() : app_.dt_s;
        cfg.record_interval_s = std::max(60.0, cfg.dt_s);
        cfg.live_callback_stride_steps = (offline_search_ && offline_search_->isChecked()) ? 1000000000 : (live_stride_ ? live_stride_->value() : 16);
        cfg.max_live_states_per_frame = static_cast<std::size_t>(max_live_draw_ ? max_live_draw_->value() : 6000);
        cfg.max_pruned_states_per_frame = static_cast<std::size_t>(max_pruned_draw_ ? max_pruned_draw_->value() : 0);

        cfg.constraints.target.position_m = {target_x_km_->value() * 1000.0, target_y_km_->value() * 1000.0};
        cfg.constraints.target.position_reference_body_index = selected_position_frame_body_index();
        cfg.constraints.target.velocity_m_s = {target_vx_->value(), target_vy_->value()};
        cfg.constraints.target.position_tolerance_m = target_pos_tol_km_->value() * 1000.0;
        cfg.constraints.target.velocity_tolerance_m_s = target_vel_tol_->value();
        cfg.constraints.target.require_velocity = require_velocity_ && require_velocity_->isChecked();
        cfg.constraints.target.velocity_reference_body_index = target_velocity_ref_combo_ ? target_velocity_ref_combo_->currentData().toInt() : -1;
        if (cfg.constraints.target.velocity_reference_body_index == -2) cfg.constraints.target.velocity_reference_body_index = selected_target_body_index();
        cfg.constraints.max_time_s = max_time_days_->value() * DAY;
        cfg.constraints.max_delta_v_m_s = max_dv_->value();
        cfg.constraints.min_altitude_m = min_alt_km_->value() * 1000.0;
        cfg.constraints.post_target_analysis_time_s = (post_arrival_hours_ ? post_arrival_hours_->value() : 6.0) * 3600.0;

        const int mode_idx = control_mode_combo_ ? control_mode_combo_->currentIndex() : 1;
        switch (mode_idx) {
            case 0: cfg.policy.control_mode = ReachControlMode2D::CoastOnly; break;
            case 1: cfg.policy.control_mode = ReachControlMode2D::ImpulsiveSpray; break;
            case 2: cfg.policy.control_mode = ReachControlMode2D::ContinuousThrust; break;
            default: cfg.policy.control_mode = ReachControlMode2D::ImpulsiveSpray; break;
        }
        cfg.policy.sample_along_source_orbit = initial_set_combo_ && initial_set_combo_->currentIndex() == 1;
        cfg.policy.initial_set_mode = cfg.policy.sample_along_source_orbit ? ReachInitialSetMode2D::OrbitEverywhere : ReachInitialSetMode2D::CurrentStateCloud;
        cfg.policy.initial_position_noise_m = (initial_pos_sigma_km_ ? initial_pos_sigma_km_->value() : 10.0) * 1000.0;
        cfg.policy.apply_initial_velocity_perturbations = initial_velocity_perturb_ ? initial_velocity_perturb_->isChecked() : true;
        cfg.policy.initial_velocity_noise_m_s = (cfg.policy.apply_initial_velocity_perturbations && initial_vel_sigma_) ? initial_vel_sigma_->value() : 0.0;
        if (cfg.policy.control_mode == ReachControlMode2D::CoastOnly && cfg.policy.initial_position_noise_m <= 0.0 && cfg.policy.initial_velocity_noise_m_s <= 0.0) {
            cfg.policy.initial_position_noise_m = 10.0e3;
            cfg.policy.apply_initial_velocity_perturbations = true;
            cfg.policy.initial_velocity_noise_m_s = 1.0;
        }
        cfg.policy.random_burns = cfg.policy.control_mode != ReachControlMode2D::CoastOnly;
        cfg.policy.burn_probability_per_step = burn_probability_ ? burn_probability_->value() : 0.08;
        cfg.policy.max_impulse_m_s = max_impulse_ ? max_impulse_->value() : 3250.0;
        cfg.policy.high_impulse_accel_m_s2 = high_impulse_accel_ ? high_impulse_accel_->value() : 8.0;
        cfg.policy.high_impulse_min_burn_s = high_impulse_min_s_ ? high_impulse_min_s_->value() : 15.0;
        cfg.policy.high_impulse_max_burn_s = high_impulse_max_s_ ? high_impulse_max_s_->value() : 420.0;
        cfg.policy.continuous_thrust_accel_m_s2 = continuous_accel_ ? continuous_accel_->value() : 0.003;
        cfg.policy.thrust_probability_per_step = 1.0;
        cfg.policy.thrust_coast_probability = 0.0;
        cfg.policy.thrust_direction_hold_s = hold_s_ ? hold_s_->value() : 1800.0;
        cfg.policy.prograde_retrograde_only = prograde_retrograde_only_ ? prograde_retrograde_only_->isChecked() : true;
        const int oe = orbital_energy_combo_ ? orbital_energy_combo_->currentIndex() : 1;
        cfg.policy.orbital_energy_burn_mode = oe == 0 ? ReachOrbitalEnergyBurnMode2D::None
            : (oe == 2 ? ReachOrbitalEnergyBurnMode2D::OrbitalEnergyOnly : ReachOrbitalEnergyBurnMode2D::OrbitalEnergyBiased);
        cfg.policy.oberth_biased_burns = cfg.policy.orbital_energy_burn_mode != ReachOrbitalEnergyBurnMode2D::None;
        if (cfg.policy.control_mode == ReachControlMode2D::CoastOnly) {
            cfg.policy.max_impulse_m_s = 0.0;
            cfg.policy.burn_probability_per_step = 0.0;
            cfg.policy.high_impulse_accel_m_s2 = 0.0;
            cfg.policy.continuous_thrust_accel_m_s2 = 0.0;
            cfg.policy.thrust_probability_per_step = 0.0;
        }
        cfg.policy.thrust_arc_mode = ReachThrustArcMode2D::FullContinuous;

        // The simplified ray page deliberately disables child spawning and
        // special route seeds. First get plain ray spawning/tracing correct.
        cfg.policy.spawn_offspring_to_fill_phase_gaps = false;
        cfg.policy.offspring_probability = 0.0;
        cfg.policy.offspring_count = 0;
        cfg.policy.flyby_aimpoint_bias = false;
        cfg.policy.cr3bp_gateway_bias = false;
        cfg.policy.weak_capture_bias = false;
        cfg.policy.lambert_like_seed_bias = false;
        cfg.search_focus = ReachSearchFocus2D::BroadDiscovery;
        cfg.rank_criteria.clear();

        // For this reset, avoid algorithmic pruning while the rays are still
        // being debugged. The grid is still populated for diagnostics/frame
        // awareness, but max_tracers_per_cell is high enough that normal rays
        // are not killed just because they share a coarse cell.
        cfg.grid.pruning_mode = ReachPruningMode2D::RawDensity;
        cfg.grid.include_time_in_density_key = false;
        cfg.grid.include_remaining_dv_in_density_key = false;
        cfg.grid.cell_x_m = std::max(250e3, cfg.constraints.target.position_tolerance_m);
        cfg.grid.cell_y_m = cfg.grid.cell_x_m;
        cfg.grid.cell_vx_m_s = std::max(50.0, cfg.constraints.target.velocity_tolerance_m_s * 0.5);
        cfg.grid.cell_vy_m_s = cfg.grid.cell_vx_m_s;
        cfg.grid.max_live_tracers = std::min<std::size_t>(200000, std::max<std::size_t>(cfg.initial_tracers, cfg.initial_tracers + 2000));
        cfg.grid.max_tracers_per_cell = static_cast<int>(std::min<std::size_t>(cfg.initial_tracers, 500000));
        const int frame_body = selected_pruning_frame_body_index();
        if (frame_body >= 0) {
            cfg.grid.phase_frame.mode = ReachPhaseGridFrameMode2D::BodyRelativeInertial;
            cfg.grid.phase_frame.primary_body_index = frame_body;
        } else {
            cfg.grid.phase_frame.mode = ReachPhaseGridFrameMode2D::Inertial;
            cfg.grid.phase_frame.primary_body_index = -1;
        }

        cfg.should_cancel = [this](){ return reach_cancel_requested_; };

        reach_cancel_requested_ = false;
        clear_after_cancel_ = false;
        reach_search_running_ = true;
        pre_search_paused_ = app_.universe.paused;
        app_.universe.paused = true;
        app_.paused = true;
        if (tabs_) tabs_->setCurrentIndex(1);
        if (stop_search_button_) stop_search_button_->setEnabled(true);
        QApplication::setOverrideCursor(Qt::WaitCursor);

        append_log(QString("Ray search checkpoint saved; running (%1, tracers=%2, start=%9, spread=%3 km/%4 m/s, max time=%5 d, dt=%8 s, max Δv=%6 m/s, frame=%7, target ref=%10)...")
            .arg(QString::fromStdString(reach_control_mode_name(cfg.policy.control_mode)))
            .arg(static_cast<int>(cfg.initial_tracers))
            .arg(cfg.policy.initial_position_noise_m / 1000.0, 0, 'f', 2)
            .arg(cfg.policy.initial_velocity_noise_m_s, 0, 'f', 2)
            .arg(cfg.constraints.max_time_s / DAY, 0, 'f', 3)
            .arg(cfg.constraints.max_delta_v_m_s, 0, 'f', 0)
            .arg(frame_body >= 0 ? QString::fromStdString(app_.universe.objects()[frame_body]->name()) : QString("Inertial"))
            .arg(cfg.dt_s, 0, 'f', 1)
            .arg(cfg.policy.sample_along_source_orbit ? QString("full orbit") : QString("current state"))
            .arg(cfg.constraints.target.position_reference_body_index >= 0 ? QString::fromStdString(app_.universe.objects()[cfg.constraints.target.position_reference_body_index]->name()) : QString("inertial")));

        bool canceled = false;
        try {
            if (!reach_checkpoint_.valid) save_reachability_checkpoint();
            auto problem = make_reachability_problem_from_current_or_checkpoint(sc);
            precompute_reach_body_ephemerides(problem, cfg.constraints.max_time_s, cfg.dt_s);
            last_reach_problem_ = problem;
            have_last_reach_problem_ = true;
            if (reach_view_) reach_view_->problem = &last_reach_problem_;
            rebuild_diagnostic_reference_combo();
            const bool refining = pending_refinement_.enabled;
            const auto previous_ranked = refining ? reach_.ranked_paths : std::vector<ReachPath2D>{};
            ReachabilitySearchResult2D new_result = run_reachability_search(problem, cfg, [this](const LiveTracerFrame2D& frame){
                live_ = frame;
                sync_reach_toggles();
                sync_diagnostics();
                refresh_views_only();
                QApplication::processEvents();
            });
            if (refining) {
                new_result.ranked_paths.insert(new_result.ranked_paths.begin(), previous_ranked.begin(), previous_ranked.end());
                std::sort(new_result.ranked_paths.begin(), new_result.ranked_paths.end(), [](const ReachPath2D& a, const ReachPath2D& b){ return a.score < b.score; });
                if (new_result.ranked_paths.size() > cfg.max_ranked_paths) new_result.ranked_paths.resize(cfg.max_ranked_paths);
                pending_refinement_ = {};
            }
            reach_ = std::move(new_result);
            canceled = reach_cancel_requested_;
            if (clear_after_cancel_) {
                reach_ = {};
                live_ = {};
            }
            update_routes_table();
            sync_diagnostics();
            if (canceled) {
                append_log(clear_after_cancel_ ? "Ray search stopped and cleared." : "Ray search stopped. Partial live state is still shown.");
            } else {
                append_log(QString("Trajectory search complete: %1 feasible solutions in %8 families; %2 stopped/pruned candidates retained internally, %3 occupied sparse-grid cells, %4 live/success points, total spawned=%5, last-frame burns=%6 impulse / %7 finite-thrust.")
                    .arg(static_cast<int>(reach_.ranked_paths.size()))
                    .arg(static_cast<int>(reach_.pruned_paths.size()))
                    .arg(static_cast<int>(reach_.occupied_cells.size()))
                    .arg(static_cast<int>(reach_.final_live_frame.live_states.size() + reach_.final_live_frame.success_states.size()))
                    .arg(static_cast<int>(reach_.final_live_frame.total_spawned))
                    .arg(static_cast<int>(reach_.final_live_frame.impulse_burns_this_frame))
                    .arg(static_cast<int>(reach_.final_live_frame.continuous_burns_this_frame))
                    .arg(static_cast<int>(reach_.search_summary.families.size())));
            }
        } catch (const std::exception& e) {
            append_log(QString("Reachability failed: ") + e.what());
        }

        QApplication::restoreOverrideCursor();
        reach_search_running_ = false;
        reach_cancel_requested_ = false;
        clear_after_cancel_ = false;
        if (stop_search_button_) stop_search_button_->setEnabled(false);
        app_.universe.paused = pre_search_paused_;
        app_.paused = app_.universe.paused;
        refresh();
    }

    void sync_reach_toggles() {
        if (!reach_view_) return;
        reach_view_->show_live = show_live_ ? show_live_->isChecked() : true;
        reach_view_->show_pruned = show_pruned_ ? show_pruned_->isChecked() : true;
        reach_view_->show_routes = show_routes_ ? show_routes_->isChecked() : true;
        reach_view_->show_all_ranked_routes = show_all_routes_ ? show_all_routes_->isChecked() : true;
        reach_view_->problem = have_last_reach_problem_ ? &last_reach_problem_ : nullptr;
        sync_route_playback();
    }

    void update_routes_table() {
        if (!route_table_) return;
        route_table_->setSortingEnabled(false);
        const int rows = static_cast<int>(std::min<std::size_t>(reach_.ranked_paths.size(), 300));
        route_table_->setRowCount(rows);
        for (int r = 0; r < rows; ++r) {
            const auto& p = reach_.ranked_paths[static_cast<std::size_t>(r)];
            auto set = [&](int c, const QString& v){ auto* item = new RouteTableItem(v); item->setData(Qt::UserRole, r); route_table_->setItem(r, c, item); };
            set(0, QString::number(r+1));
            set(1, QString::number(static_cast<qulonglong>(p.id)));
            set(2, QString::number(p.score, 'f', 3));
            set(3, QString::fromStdString(p.classification));
            set(4, p.target_hit_time_s >= 0.0 ? QString::number(p.target_hit_time_s / DAY, 'f', 3) : QString("—"));
            set(5, QString::number(p.closest_target_distance_m/1000.0, 'f', 2));
            set(6, QString::number(p.closest_target_relative_speed_m_s, 'f', 2));
            set(7, QString::number(p.miss_distance_m/1000.0, 'f', 2));
            set(8, QString::number(p.final_relative_speed_m_s, 'f', 2));
            set(9, QString::number(p.delta_v_used_m_s, 'f', 2));
            set(10, QString::number(p.propellant_used_kg, 'f', 2));
            set(11, QString::number(p.time_s / DAY, 'f', 3));
            set(12, QString::number(static_cast<int>(p.maneuvers.size())));
            set(13, p.closest_body_altitude_m < 1.0e290 ? QString::number(p.closest_body_altitude_m / 1000.0, 'f', 2) : QString("—"));
            QString ev;
            for (const auto& e : p.events) {
                if (!ev.isEmpty()) ev += ", ";
                ev += QString::fromStdString(reach_event_kind_name(e.kind));
                if (ev.size() > 90) { ev += "..."; break; }
            }
            set(14, ev.isEmpty() ? QString::number(static_cast<int>(p.events.size())) : ev);
        }
        route_table_->setSortingEnabled(true);
    }

    void observe_selected_route() {
        if (!route_table_ || route_table_->currentRow() < 0) return;
        selected_route_indices_ = selected_route_indices_from_table();
        playback_route_ = route_index_for_table_row(route_table_->currentRow());
        if (selected_route_indices_.empty() && playback_route_ >= 0) selected_route_indices_.push_back(playback_route_);
        play_all_routes_ = selected_route_indices_.size() > 1;
        playback_time_s_ = 0.0;
        if (tabs_) tabs_->setCurrentIndex(1);
        sync_route_playback();
        sync_diagnostics();
        refresh();
    }

    void sync_route_playback() {
        if (reach_view_) {
            reach_view_->highlighted_route = playback_route_;
            reach_view_->playback_route = playback_route_;
            reach_view_->playback_all_routes = play_all_routes_;
            reach_view_->playback_t_s = playback_time_s_;
            reach_view_->displayed_routes = selected_route_indices_;
            reach_view_->problem = have_last_reach_problem_ ? &last_reach_problem_ : nullptr;
        }
    }

    void explore_nearby_selected_route() {
        if (!route_table_ || route_table_->currentRow() < 0) { append_log("Select a ranked route first, then click Explore Nearby."); return; }
        const int row = route_index_for_table_row(route_table_->currentRow());
        if (row < 0 || row >= static_cast<int>(reach_.ranked_paths.size())) return;
        pending_refinement_ = make_refinement_from_path(reach_.ranked_paths[static_cast<std::size_t>(row)]);
        if (tracer_count_) tracer_count_->setValue(std::max(150, tracer_count_->value() / 3));
        if (show_all_routes_) show_all_routes_->setChecked(true);
        if (tabs_) tabs_->setCurrentIndex(1);
        append_log(QString("Exploring nearby variants of ranked route %1. Starting a narrower search from perturbed initial states and perturbed burn timing/magnitude.").arg(row + 1));
        run_reachability();
    }


    void append_log(const QString& msg) {
        if (log_) log_->append(msg);
    }
};

} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    MainWindow w;
    w.show();
    return app.exec();
}
