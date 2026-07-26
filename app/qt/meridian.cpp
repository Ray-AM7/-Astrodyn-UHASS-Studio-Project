#include "meridian/Presets.hpp"
#include "meridian/Universe.hpp"
#include "meridian/astro.hpp"
#include "meridian/reachability/reachability.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QGridLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QProgressBar>
#include <QPushButton>
#include <QRadialGradient>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QSplitter>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTableWidget>
#include <QTextEdit>
#include <QToolButton>
#include <QTimer>
#include <QVBoxLayout>
#include <QVariant>
#include <QWheelEvent>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace meridian;

namespace {
constexpr double DAY = 86400.0;
constexpr double EPS = 1e-9;

enum class WorkspaceMode { Sandbox = 0, Reachability = 1, TrajectoryViewer = 2 };

struct Star2D { Vec2 r; double b = 1.0; double s = 1.0; };

struct ObjectRuntimeSnapshot {
    std::string name;
    Vec2 position;
    Vec2 velocity;
    std::vector<Vec2> trail;
    bool visible = true;
    bool continuous_burn = false;
    double continuous_accel = 0.0;
};

struct UniverseRuntimeSnapshot {
    double time_s = 0.0;
    bool paused = true;
    bool collisions_enabled = true;
    int selected_index = -1;
    std::vector<ObjectRuntimeSnapshot> objects;
};

struct TimedImpulse {
    double time_s = 0.0;
    std::string object_name;
    Vec2 delta_v;
};

struct AppState {
    Universe universe;
    PropagationMethod method = PropagationMethod::VelocityVerlet;
    double dt = 60.0;
    double local_dt = 30.0;
    int steps_per_frame = 10;
    double meters_per_pixel = 1.0e6;
    Vec2 center{0.0, 0.0};
    bool stars = true;
    bool trails = true;
    bool labels = true;
    bool barycenter_marker = true;
    bool true_sizes = true;
    bool follow_selected = false;
    bool corotating_frame = false;
    int corot_origin_index = -1;
    int corot_axis_index = -1;
    int trail_reference_index = -1;
    WorkspaceMode mode = WorkspaceMode::Sandbox;
    double impulse_m_s = 10.0;
    double spawn_radius_m = 1.0e7;
    std::vector<Star2D> starfield;
};

std::vector<Star2D> makeStars() {
    std::mt19937 rng(1234);
    std::uniform_real_distribution<double> p(-6.0e12, 6.0e12), b(0.25, 1.0), s(0.7, 2.1);
    std::vector<Star2D> out;
    out.reserve(7000);
    for (int i = 0; i < 7000; ++i) out.push_back({{p(rng), p(rng)}, b(rng), s(rng)});
    return out;
}

QColor colorOf(const SpaceObject& o, int alpha = 255) {
    return QColor(o.colorR(), o.colorG(), o.colorB(), alpha);
}

Vec2 rotateViewPoint(const Vec2& v, double a) {
    const double c = std::cos(a), s = std::sin(a);
    return {c * v.x - s * v.y, s * v.x + c * v.y};
}

QColor lerpColor(const QColor& a, const QColor& b, double u, int alpha = 255) {
    u = std::clamp(u, 0.0, 1.0);
    return QColor(
        static_cast<int>(a.red() + u * (b.red() - a.red())),
        static_cast<int>(a.green() + u * (b.green() - a.green())),
        static_cast<int>(a.blue() + u * (b.blue() - a.blue())),
        alpha
    );
}


QColor deltaVColor(double remaining_fraction, int alpha = 210) {
    const double f = std::clamp(remaining_fraction, 0.0, 1.0);
    // Remaining-Δv palette, high to low:
    // white -> yellow -> orange -> red -> pink -> purple.
    if (f >= 0.80) return lerpColor(QColor(255,225,90), QColor(255,255,250), (f - 0.80) / 0.20, alpha);
    if (f >= 0.60) return lerpColor(QColor(255,145,45), QColor(255,225,90), (f - 0.60) / 0.20, alpha);
    if (f >= 0.40) return lerpColor(QColor(235,55,55), QColor(255,145,45), (f - 0.40) / 0.20, alpha);
    if (f >= 0.20) return lerpColor(QColor(225,70,145), QColor(235,55,55), (f - 0.20) / 0.20, alpha);
    return lerpColor(QColor(120,60,190), QColor(225,70,145), f / 0.20, alpha);
}

constexpr int TABLE_SORT_VALUE_ROLE = Qt::UserRole + 100;

class NumericTableWidgetItem final : public QTableWidgetItem {
public:
    NumericTableWidgetItem(const QString& text, double value) : QTableWidgetItem(text) {
        setData(TABLE_SORT_VALUE_ROLE, value);
    }

    bool operator<(const QTableWidgetItem& other) const override {
        return data(TABLE_SORT_VALUE_ROLE).toDouble() < other.data(TABLE_SORT_VALUE_ROLE).toDouble();
    }
};

class View final : public QWidget {
public:
    AppState* app = nullptr;
    std::vector<ReachPath2D>* displayed = nullptr;
    LiveTracerFrame2D* live = nullptr;
    std::function<void()> selectionChanged;
    std::function<void()> manualPanStarted;
    std::function<Vec2(const ReachPath2D&, const ReachSample2D&)> routePoint;

    explicit View(QWidget* parent = nullptr) : QWidget(parent) {
        setMinimumSize(850, 600);
        setFocusPolicy(Qt::StrongFocus);
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        QLinearGradient g(rect().topLeft(), rect().bottomRight());
        g.setColorAt(0, QColor(4, 6, 16));
        g.setColorAt(0.55, QColor(8, 11, 30));
        g.setColorAt(1, QColor(11, 5, 22));
        p.fillRect(rect(), g);
        drawStars(p);
        drawWorld(p);
        if (app && app->mode != WorkspaceMode::Sandbox) drawReach(p);
        p.setPen(QColor(220, 230, 255));
        const double shown = app ? app->universe.timeS() : 0.0;
        const QString mode = app && app->mode == WorkspaceMode::TrajectoryViewer ? "Trajectory Viewer" :
                             app && app->mode == WorkspaceMode::Reachability ? "Reachability" : "Sandbox";
        p.drawText(14, 22, QString("%1 | global t=%2 d | scroll zoom, right-drag pan, left-click select")
                                 .arg(mode).arg(shown / DAY, 0, 'f', 5));
    }

    void wheelEvent(QWheelEvent* e) override {
        if (!app) return;
        app->meters_per_pixel *= std::pow(1.18, -e->angleDelta().y() / 120.0);
        app->meters_per_pixel = std::clamp(app->meters_per_pixel, 1.0, 1.0e15);
        update();
    }

    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() == Qt::RightButton) {
            drag_ = true;
            last_ = e->position();
            if (app) app->follow_selected = false;
            if (manualPanStarted) manualPanStarted();
            return;
        }
        if (e->button() != Qt::LeftButton || !app) return;
        int best = -1;
        double best_distance = 28.0;
        for (int i = 0; i < static_cast<int>(app->universe.objects().size()); ++i) {
            const auto& object = app->universe.objects()[i];
            if (!object->isVisible()) continue;
            const QPointF z = screenPoint(object->position());
            const double d = std::hypot(z.x() - e->position().x(), z.y() - e->position().y());
            if (d < best_distance) { best_distance = d; best = i; }
        }
        if (best >= 0) {
            app->universe.selectIndex(best);
            if (selectionChanged) selectionChanged();
            update();
        }
    }

    void mouseMoveEvent(QMouseEvent* e) override {
        if (!drag_ || !app) return;
        const QPointF d = e->position() - last_;
        app->center.x -= d.x() * app->meters_per_pixel;
        app->center.y += d.y() * app->meters_per_pixel;
        last_ = e->position();
        update();
    }

    void mouseReleaseEvent(QMouseEvent* e) override {
        if (e->button() == Qt::RightButton) drag_ = false;
    }

private:
    bool drag_ = false;
    QPointF last_;

    Vec2 framePoint(Vec2 r) const {
        if (!app || !app->corotating_frame) return r;
        const auto& objects = app->universe.objects();
        if (app->corot_origin_index < 0 || app->corot_axis_index < 0 ||
            app->corot_origin_index >= static_cast<int>(objects.size()) ||
            app->corot_axis_index >= static_cast<int>(objects.size()) ||
            app->corot_origin_index == app->corot_axis_index) return r;
        const Vec2 origin = objects[app->corot_origin_index]->position();
        const Vec2 axis = objects[app->corot_axis_index]->position() - origin;
        return rotateViewPoint(r - origin, -std::atan2(axis.y, axis.x));
    }

    QPointF screenPoint(Vec2 r) const {
        const Vec2 fr = framePoint(r);
        return {
            width() / 2.0 + (fr.x - app->center.x) / app->meters_per_pixel,
            height() / 2.0 - (fr.y - app->center.y) / app->meters_per_pixel
        };
    }

    void drawStars(QPainter& p) {
        if (!app || !app->stars) return;
        p.setPen(Qt::NoPen);
        for (const auto& star : app->starfield) {
            const QPointF z = screenPoint(star.r);
            if (!rect().contains(z.toPoint())) continue;
            const int c = static_cast<int>(120 + 130 * star.b);
            p.setBrush(QColor(c, c, c + 10, 150));
            p.drawEllipse(z, star.s, star.s);
        }
    }

    void drawWorld(QPainter& p) {
        if (!app) return;
        if (app->barycenter_marker) {
            const QPointF o = screenPoint(app->universe.barycenterPosition());
            p.setPen(QPen(QColor(255, 255, 255, 90), 1));
            p.drawLine(o + QPointF(-10, 0), o + QPointF(10, 0));
            p.drawLine(o + QPointF(0, -10), o + QPointF(0, 10));
        }

        if (app->trails) {
            const auto& objects = app->universe.objects();
            const SpaceObject* ref = nullptr;
            if (app->trail_reference_index >= 0 && app->trail_reference_index < static_cast<int>(objects.size()))
                ref = objects[app->trail_reference_index].get();
            for (const auto& object : objects) {
                if (!object->isVisible()) continue;
                const bool replay_tracer = object->name().rfind("Reach tracer ", 0) == 0;
                if (app->mode == WorkspaceMode::TrajectoryViewer && replay_tracer) continue;
                const auto& trail = object->trail();
                if (trail.size() < 2) continue;
                const auto& ref_trail = ref ? ref->trail() : trail;
                const std::size_t common = ref ? std::min(trail.size(), ref_trail.size()) : trail.size();
                if (common < 2) continue;
                const std::size_t object_start = trail.size() - common;
                const std::size_t ref_start = ref ? ref_trail.size() - common : 0;
                const std::size_t stride = std::max<std::size_t>(1, common / 1800);
                p.save();
                p.setBrush(Qt::NoBrush);
                p.setPen(QPen(colorOf(*object, 90), 1));
                bool have_previous = false;
                QPointF previous;
                for (std::size_t j = 0; j < common; j += stride) {
                    Vec2 world = trail[object_start + j];
                    if (ref) world = world - ref_trail[ref_start + j] + ref->position();
                    const QPointF current = screenPoint(world);
                    if (!std::isfinite(current.x()) || !std::isfinite(current.y())) { have_previous = false; continue; }
                    if (have_previous) {
                        const double max_segment = 4.0 * std::hypot(static_cast<double>(width()), static_cast<double>(height()));
                        if (std::hypot(current.x() - previous.x(), current.y() - previous.y()) <= max_segment)
                            p.drawLine(previous, current);
                    }
                    previous = current;
                    have_previous = true;
                }
                p.restore();
            }
        }

        for (const auto& object : app->universe.objects()) {
            if (!object->isVisible()) continue;
            const QPointF z = screenPoint(object->position());
            const bool replay_tracer = object->name().rfind("Reach tracer ", 0) == 0;
            QColor c = colorOf(*object, object->isGravityEnabled() ||
                               object->kind() == SpaceObjectKind::SpaceCraft ||
                               object->kind() == SpaceObjectKind::TestParticle ? 255 : 120);
            double radius_px = 0.0;
            if (replay_tracer) {
                radius_px = object->isSelected() ? 2.2 : 1.45;
                p.setBrush(c);
                p.setPen(object->isSelected() ? QPen(Qt::white, 1.0) : Qt::NoPen);
                p.drawEllipse(z, radius_px, radius_px);
            } else {
                radius_px = app->true_sizes ? object->radiusM() / app->meters_per_pixel : object->drawRadiusPx();
                if (object->isSelected()) radius_px = std::max(radius_px, 4.0);
                radius_px = std::max(radius_px, 1.2);
                if (app->true_sizes) radius_px = std::min(radius_px, 4.0 * std::max(width(), height()));
                QRadialGradient gradient(z, radius_px * 1.4);
                gradient.setColorAt(0, c.lighter(155));
                gradient.setColorAt(0.65, c);
                gradient.setColorAt(1, QColor(c.red() / 3, c.green() / 3, c.blue() / 3, 30));
                p.setBrush(gradient);
                p.setPen(object->isSelected() ? QPen(Qt::white, 2.2) : Qt::NoPen);
                p.drawEllipse(z, radius_px, radius_px);
            }
            const bool show_label = app->mode == WorkspaceMode::TrajectoryViewer && replay_tracer
                ? object->isSelected()
                : app->labels;
            if (show_label) {
                p.setPen(object->isSelected() ? QColor(255,255,255) : QColor(210,220,245,190));
                p.drawText(z + QPointF(radius_px + 6, -radius_px - 5), QString::fromStdString(object->name()));
            }
        }

        if (const auto* selected = app->universe.selected(); selected && selected->isVisible()) {
            const QPointF a = screenPoint(selected->position());
            const QPointF b = screenPoint(selected->position() + selected->velocity() * std::max(1.0, app->dt * 180.0));
            p.setPen(QPen(QColor(255,255,255,160), 1.5));
            p.drawLine(a, b);
        }
    }

    void drawReach(QPainter& p) {
        const bool viewer = app && app->mode == WorkspaceMode::TrajectoryViewer;
        const double viewer_time = app ? app->universe.timeS() : 0.0;

        if (viewer && displayed) {
            for (const auto& route : *displayed) {
                if (route.samples.size() < 2) continue;
                const auto route_world = [&](const ReachSample2D& sample) {
                    return routePoint ? routePoint(route, sample) : sample.state.r_m;
                };
                for (std::size_t i = 1; i < route.samples.size(); ++i) {
                    if (route.samples[i - 1].time_s > viewer_time) break;
                    const double initial_budget = route.samples.front().remaining_delta_v_m_s > 0.0
                        ? route.samples.front().remaining_delta_v_m_s
                        : std::max(1.0, route.remaining_delta_v_m_s + route.delta_v_used_m_s);
                    const double segment_remaining = 0.5 * (route.samples[i-1].remaining_delta_v_m_s +
                                                            route.samples[i].remaining_delta_v_m_s);
                    const QColor c = deltaVColor(segment_remaining / std::max(1.0, initial_budget),
                                                 route.success ? 220 : 155);
                    p.setPen(QPen(c, route.success ? 2.0 : 1.15));
                    QPointF a = screenPoint(route_world(route.samples[i-1]));
                    QPointF b = screenPoint(route_world(route.samples[i]));
                    if (route.samples[i].time_s > viewer_time) {
                        const double den = route.samples[i].time_s - route.samples[i-1].time_s;
                        const double u = den > 0 ? std::clamp((viewer_time - route.samples[i-1].time_s) / den, 0.0, 1.0) : 0.0;
                        ReachSample2D partial;
                        partial.time_s = viewer_time;
                        partial.state.r_m = route.samples[i-1].state.r_m + u * (route.samples[i].state.r_m - route.samples[i-1].state.r_m);
                        partial.state.v_m_s = route.samples[i-1].state.v_m_s + u * (route.samples[i].state.v_m_s - route.samples[i-1].state.v_m_s);
                        partial.remaining_delta_v_m_s = route.samples[i-1].remaining_delta_v_m_s +
                            u * (route.samples[i].remaining_delta_v_m_s - route.samples[i-1].remaining_delta_v_m_s);
                        partial.thrusting = route.samples[i-1].thrusting || route.samples[i].thrusting;
                        b = screenPoint(route_world(partial));
                    }
                    p.drawLine(a, b);
                    if (route.samples[i].time_s > viewer_time) break;
                }
            }
        }

        if (app && app->mode == WorkspaceMode::Reachability && live) {
            for (std::size_t i = 0; i < live->live_states.size(); ++i) {
                const double remaining = i < live->live_remaining_delta_v_m_s.size()
                    ? live->live_remaining_delta_v_m_s[i] : live->delta_v_budget_m_s;
                const double fraction = live->delta_v_budget_m_s > 0.0
                    ? remaining / live->delta_v_budget_m_s : 0.0;
                const QPointF point = screenPoint(live->live_states[i].r_m);
                const QColor body = deltaVColor(fraction, 205);
                p.setBrush(body);
                p.setPen(Qt::NoPen);
                // Small, translucent particles read as a spray rather than
                // large bubble-like markers and are inexpensive to render.
                p.drawEllipse(point, 1.35, 1.35);
            }
        }
    }
};

class MainWindow final : public QMainWindow {
public:
    MainWindow() {
        app_.starfield = makeStars();
        loadEarthMoonPreset(app_.universe);
        setWindowTitle("Meridian — Spacecraft Dynamics and Reachability");
        resize(1750, 1000);
        theme();
        build();
        rebuildObjects();
        captureBaseline();
        timer_ = new QTimer(this);
        connect(timer_, &QTimer::timeout, this, [this] { tick(); });
        timer_->start(16);
    }

private:
    AppState app_;
    View* view_ = nullptr;
    QStackedWidget* controls_ = nullptr;
    QTabWidget* main_tabs_ = nullptr;
    QComboBox *mode_ = nullptr, *selected_ = nullptr, *preset_ = nullptr;
    QComboBox *target_body_ = nullptr, *target_frame_ = nullptr, *target_ref_body_ = nullptr;
    QComboBox *target_distance_origin_ = nullptr;
    QComboBox *tracer_ref_body_ = nullptr, *tracer_source_ = nullptr;
    QComboBox *trail_ref_body_ = nullptr, *corot_origin_ = nullptr, *corot_axis_ = nullptr;
    QComboBox *search_mode_ = nullptr, *spawn_mode_ = nullptr, *bias_mode_ = nullptr;
    QComboBox *direction_mode_ = nullptr, *continuous_direction_policy_ = nullptr;
    QComboBox *hub_integrator_ = nullptr;

    QLabel *info_ = nullptr, *run_status_ = nullptr, *local_dt_label_ = nullptr;
    QProgressBar* progress_ = nullptr;
    QTableWidget* table_ = nullptr;
    QTextEdit* log_ = nullptr;

    QDoubleSpinBox *max_days_ = nullptr, *max_dv_ = nullptr, *target_x_ = nullptr, *target_y_ = nullptr;
    QDoubleSpinBox *target_vx_ = nullptr, *target_vy_ = nullptr, *position_tolerance_ = nullptr, *velocity_tolerance_ = nullptr;
    QDoubleSpinBox *cell_global_ = nullptr, *cell_local_ = nullptr, *delta_v_step_ = nullptr, *minimum_delta_v_ = nullptr;
    QDoubleSpinBox *burn_chance_ = nullptr, *continuous_accel_fixed_ = nullptr, *continuous_accel_min_ = nullptr;
    QDoubleSpinBox *continuous_accel_max_ = nullptr, *continuous_accel_step_ = nullptr;
    QDoubleSpinBox *selected_position_variation_ = nullptr, *selected_velocity_variation_ = nullptr;
    QDoubleSpinBox *full_orbit_velocity_variation_ = nullptr, *gravity_significance_ = nullptr;
    QDoubleSpinBox *local_influence_radius_ = nullptr, *encounter_influence_radius_ = nullptr;
    QDoubleSpinBox *gravity_switch_ratio_ = nullptr, *event_guidance_strength_ = nullptr;
    QDoubleSpinBox *guided_direction_fraction_ = nullptr;
    QDoubleSpinBox *event_window_fraction_ = nullptr, *event_ramp_width_ = nullptr;
    QDoubleSpinBox *event_ramp_sharpness_ = nullptr, *event_ramp_before_ = nullptr, *event_ramp_after_ = nullptr;
    QDoubleSpinBox *periapsis_weight_ = nullptr, *apoapsis_weight_ = nullptr;
    QDoubleSpinBox *encounter_weight_ = nullptr, *target_weight_ = nullptr;
    QDoubleSpinBox *burn_cooldown_ = nullptr;
    QDoubleSpinBox *non_event_reserve_ = nullptr, *non_event_burn_cap_ = nullptr;
    QDoubleSpinBox *target_window_horizon_ = nullptr, *target_window_multiplier_ = nullptr;
    QDoubleSpinBox *encounter_radius_multiplier_ = nullptr;
    QDoubleSpinBox *hub_time_ = nullptr, *hub_dt_ = nullptr, *hub_local_dt_ = nullptr, *hub_mpp_ = nullptr;

    QSpinBox *initial_count_ = nullptr, *children_count_ = nullptr, *max_burns_ = nullptr;
    QSpinBox *density_threshold_ = nullptr, *direction_samples_ = nullptr, *hub_steps_per_frame_ = nullptr;

    QCheckBox *children_on_ = nullptr, *require_velocity_ = nullptr, *calculate_first_ = nullptr;
    QCheckBox *auto_local_burn_step_ = nullptr, *each_delta_v_step_ = nullptr, *viewer_loop_ = nullptr;
    QCheckBox *lock_continuous_accel_ = nullptr;
    QCheckBox *allow_prograde_ = nullptr, *allow_retrograde_ = nullptr;
    QCheckBox *density_eval_ = nullptr, *duplicate_remove_ = nullptr, *energy_lock_remove_ = nullptr;
    QCheckBox *boundary_remove_ = nullptr, *impact_terminate_ = nullptr, *success_terminate_ = nullptr;
    QCheckBox *hub_follow_ = nullptr, *hub_labels_ = nullptr, *hub_trails_ = nullptr;
    QCheckBox *hub_barycenter_ = nullptr, *hub_true_sizes_ = nullptr, *hub_corotating_ = nullptr;

    // Reachability progressive-disclosure containers. These are shown only
    // when their parent settings make them meaningful.
    QWidget *selected_spawn_options_ = nullptr, *orbit_spawn_options_ = nullptr;
    QWidget *target_body_options_ = nullptr, *target_reference_options_ = nullptr;
    QWidget *target_offset_options_ = nullptr;
    QWidget *velocity_window_options_ = nullptr, *child_options_ = nullptr;
    QWidget *discrete_options_ = nullptr, *continuous_options_ = nullptr;
    QWidget *fixed_accel_options_ = nullptr, *stepped_accel_options_ = nullptr;
    QWidget *proretro_options_ = nullptr, *angle_options_ = nullptr;
    QWidget *guidance_options_ = nullptr, *discrete_guidance_options_ = nullptr;
    QWidget *orbital_guidance_options_ = nullptr, *encounter_guidance_options_ = nullptr;
    QWidget *event_advanced_options_ = nullptr, *orbital_advanced_options_ = nullptr;
    QWidget *encounter_advanced_options_ = nullptr;
    QWidget *density_options_ = nullptr;

    QTimer* timer_ = nullptr;
    bool running_reachability_ = false;
    bool viewer_playing_ = false;
    double viewer_start_time_ = 0.0, viewer_end_time_ = 0.0;
    std::vector<std::uint64_t> viewer_path_ids_;
    std::vector<double> viewer_body_history_times_;
    std::unordered_map<std::string, std::vector<Vec2>> viewer_body_history_;

    ReachabilityProblem2D last_problem_;
    ReachabilitySearchConfig2D last_config_;
    ReachabilitySearchResult2D last_result_;
    LiveTracerFrame2D live_;
    std::vector<ReachPath2D> archive_, displayed_;
    std::atomic_bool cancel_{false};
    std::uint64_t archive_next_id_ = 1;
    std::unordered_map<std::uint64_t, std::vector<ReachBody2D>> archive_start_bodies_;
    std::unordered_map<std::uint64_t, State2D> archive_start_states_;
    std::unordered_map<std::uint64_t, ReachabilityProblem2D> archive_problems_;

    UniverseRuntimeSnapshot baseline_, pre_reachability_, pre_viewer_;
    bool have_baseline_ = false, have_pre_reachability_ = false, have_pre_viewer_ = false;
    std::vector<TimedImpulse> timed_impulses_;

    QDoubleSpinBox* doubleSpin(double lo, double hi, double value, int decimals = 3) {
        auto* s = new QDoubleSpinBox;
        s->setRange(lo, hi);
        s->setDecimals(decimals);
        s->setValue(value);
        s->setKeyboardTracking(false);
        return s;
    }

    QSpinBox* integerSpin(int lo, int hi, int value) {
        auto* s = new QSpinBox;
        s->setRange(lo, hi);
        s->setValue(value);
        return s;
    }

    void theme() {
        qApp->setStyleSheet(
            "QMainWindow,QWidget{background:#070914;color:#d9e7ff}"
            "QGroupBox{border:1px solid #28395d;border-radius:7px;margin-top:8px;padding:8px}"
            "QGroupBox::title{subcontrol-origin:margin;left:9px}"
            "QPushButton{background:#1d2f55;border:1px solid #38598c;border-radius:5px;padding:6px;color:white}"
            "QPushButton:hover{background:#28457a}"
            "QComboBox,QSpinBox,QDoubleSpinBox,QTextEdit,QTableWidget{background:#0b1021;color:#e8f0ff;border:1px solid #263a61;padding:3px}"
            "QHeaderView::section{background:#16223c;color:white;padding:4px}"
            "QProgressBar{border:1px solid #38598c;border-radius:4px;text-align:center}"
            "QProgressBar::chunk{background:#3976c5}"
            "QFrame#SharedHub{background:#0b1021;border:1px solid #38598c;border-radius:9px;}"
            "QFrame#SharedHub QLabel#HubLabel{color:#9fb3d8;font-size:10px;}"
            "QFrame#SharedHub QPushButton{padding:4px 7px;min-height:20px;}"
            "QFrame#SharedHub QComboBox,QFrame#SharedHub QSpinBox,QFrame#SharedHub QDoubleSpinBox{padding:2px;min-height:20px;}"
            "QCheckBox{spacing:5px;}"
            "QCheckBox::indicator{width:14px;height:14px;border:1px solid #6f83aa;border-radius:3px;background:#0d1527;}"
            "QCheckBox::indicator:hover{border-color:#9bbcff;}"
            "QCheckBox::indicator:checked{background:#3f83d8;border-color:#9fc4ff;}"
            "QToolButton{background:#101a31;border:1px solid #263a61;border-radius:5px;padding:5px;text-align:left;color:#cfe0ff;}"
            "QToolButton:checked{background:#152544;border-color:#426da8;}"
            "QTabWidget::pane{border:1px solid #28395d;border-radius:6px;top:-1px;}"
            "QTabBar::tab{background:#0d1527;border:1px solid #263a61;padding:6px 9px;}"
            "QTabBar::tab:selected{background:#1a2d50;color:white;}"
        );
    }

    void build() {
        main_tabs_ = new QTabWidget;
        main_tabs_->addTab(workspace(), "Workspace");
        main_tabs_->addTab(resultsTab(), "Trajectory Archive");
        setCentralWidget(main_tabs_);
    }

    QWidget* workspace() {
        auto* w = new QWidget;
        auto* layout = new QVBoxLayout(w);
        auto* top = new QHBoxLayout;
        top->addWidget(new QLabel("Mode"));
        mode_ = new QComboBox;
        mode_->addItems({"Sandbox", "Reachability", "Trajectory Viewer"});
        top->addWidget(mode_);
        top->addStretch();
        layout->addLayout(top);

        auto* split = new QSplitter;
        controls_ = new QStackedWidget;
        controls_->addWidget(sandboxControls());
        controls_->addWidget(reachabilityControls());
        controls_->addWidget(trajectoryViewerControls());
        view_ = new View;
        view_->app = &app_;
        view_->displayed = &displayed_;
        view_->live = &live_;
        view_->selectionChanged = [this] { rebuildObjects(); };
        view_->manualPanStarted = [this] {
            if (hub_follow_) { QSignalBlocker block(hub_follow_); hub_follow_->setChecked(false); }
            app_.follow_selected = false;
        };
        view_->routePoint = [this](const ReachPath2D& path, const ReachSample2D& sample) {
            return viewerRoutePoint(path, sample);
        };
        split->addWidget(controls_);
        split->addWidget(view_);
        split->setStretchFactor(1, 1);
        layout->addWidget(split, 1);
        layout->addWidget(sharedHub());

        connect(mode_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int index) {
            const WorkspaceMode next = static_cast<WorkspaceMode>(index);
            const WorkspaceMode previous = app_.mode;
            if (previous == WorkspaceMode::TrajectoryViewer && next != WorkspaceMode::TrajectoryViewer)
                leaveTrajectoryViewer();
            if (next == WorkspaceMode::TrajectoryViewer && previous != WorkspaceMode::TrajectoryViewer) {
                pre_viewer_ = captureSnapshot();
                have_pre_viewer_ = true;
            }
            app_.mode = next;
            controls_->setCurrentIndex(index);
            if (next != WorkspaceMode::TrajectoryViewer) viewer_playing_ = false;
            if (next == WorkspaceMode::TrajectoryViewer && previous != WorkspaceMode::TrajectoryViewer)
                reloadViewerSelection();
            updateHubForMode();
            updateGlobalTimeDisplay();
            view_->update();
        });
        return w;
    }

    QGroupBox* section(const QString& title, QLayout* layout) {
        auto* box = new QGroupBox(title);
        box->setLayout(layout);
        return box;
    }

    QWidget* expandable(const QString& title, QWidget* content, bool expanded = false) {
        auto* container = new QWidget;
        auto* layout = new QVBoxLayout(container);
        layout->setContentsMargins(0, 2, 0, 2);
        layout->setSpacing(3);
        auto* button = new QToolButton;
        button->setText(title);
        button->setCheckable(true);
        button->setChecked(expanded);
        button->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
        button->setArrowType(expanded ? Qt::DownArrow : Qt::RightArrow);
        content->setVisible(expanded);
        layout->addWidget(button);
        layout->addWidget(content);
        connect(button, &QToolButton::toggled, this, [button, content](bool open) {
            button->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
            content->setVisible(open);
        });
        return container;
    }

    QWidget* sandboxControls() {
        auto* w = new QWidget;
        auto* layout = new QVBoxLayout(w);

        auto* preset_box = new QGroupBox("Preset");
        auto* preset_form = new QFormLayout(preset_box);
        preset_ = new QComboBox;
        preset_->addItems({"Blank", "Sun-Earth-Moon + Spacecraft", "Full Solar System"});
        preset_->setCurrentIndex(1);
        auto* load = new QPushButton("Load preset at t=0");
        preset_form->addRow("preset", preset_);
        preset_form->addRow(load);
        layout->addWidget(preset_box);

        auto* objects = new QGroupBox("Objects and spawning");
        auto* object_layout = new QVBoxLayout(objects);
        selected_ = new QComboBox;
        object_layout->addWidget(selected_);
        auto* spawn_distance = doubleSpin(1.0, 1.0e13, app_.spawn_radius_m);
        object_layout->addWidget(new QLabel("orbital radius from selected gravity body (m)"));
        object_layout->addWidget(spawn_distance);
        auto* row1 = new QHBoxLayout;
        auto* add_large = new QPushButton("Add LargeBody");
        auto* add_small = new QPushButton("Add SmallBody");
        row1->addWidget(add_large); row1->addWidget(add_small);
        auto* row2 = new QHBoxLayout;
        auto* add_craft = new QPushButton("Add SpaceCraft");
        auto* add_particle = new QPushButton("Add TestParticle");
        auto* remove = new QPushButton("Remove");
        row2->addWidget(add_craft); row2->addWidget(add_particle); row2->addWidget(remove);
        object_layout->addLayout(row1); object_layout->addLayout(row2);
        layout->addWidget(objects);

        auto* selected_box = new QGroupBox("Selected object / manual burns");
        auto* selected_layout = new QVBoxLayout(selected_box);
        info_ = new QLabel;
        info_->setTextInteractionFlags(Qt::TextSelectableByMouse);
        selected_layout->addWidget(info_);
        auto* burn_row = new QHBoxLayout;
        auto* prograde = new QPushButton("Prograde impulse");
        auto* retrograde = new QPushButton("Retrograde impulse");
        burn_row->addWidget(prograde); burn_row->addWidget(retrograde);
        selected_layout->addLayout(burn_row);
        auto* impulse = doubleSpin(0.0, 1.0e6, app_.impulse_m_s);
        selected_layout->addWidget(new QLabel("Impulse Δv (m/s)"));
        selected_layout->addWidget(impulse);
        layout->addWidget(selected_box, 1);
        layout->addStretch();

        connect(load, &QPushButton::clicked, this, [this] {
            leaveTrajectoryViewer();
            if (preset_->currentIndex() == 0) loadBlankPreset(app_.universe);
            else if (preset_->currentIndex() == 1) loadEarthMoonPreset(app_.universe);
            else loadSolarSystemPreset(app_.universe);
            timed_impulses_.clear();
            captureBaseline();
            rebuildObjects();
            autoFit();
            refresh();
        });
        connect(selected_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int index) {
            app_.universe.selectIndex(index);
            updateInfo();
        });
        connect(spawn_distance, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double x) {
            app_.spawn_radius_m = x;
            app_.universe.spawnDistanceFromSelected_m = x;
        });
        auto structural_add = [this](auto add_function) {
            seekSandboxEpoch(0.0);
            (app_.universe.*add_function)();
            timed_impulses_.clear();
            captureBaseline();
            rebuildObjects();
            refresh();
        };
        connect(add_large, &QPushButton::clicked, this, [structural_add] { structural_add(&Universe::addLargeBody); });
        connect(add_small, &QPushButton::clicked, this, [structural_add] { structural_add(&Universe::addSmallBody); });
        connect(add_craft, &QPushButton::clicked, this, [structural_add] { structural_add(&Universe::addSpaceCraft); });
        connect(add_particle, &QPushButton::clicked, this, [structural_add] { structural_add(&Universe::addTestParticle); });
        connect(remove, &QPushButton::clicked, this, [this] {
            seekSandboxEpoch(0.0);
            app_.universe.removeSelected();
            timed_impulses_.clear();
            captureBaseline();
            rebuildObjects();
            refresh();
        });
        connect(impulse, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double x) { app_.impulse_m_s = x; });
        connect(prograde, &QPushButton::clicked, this, [this] { applyManualImpulse(true); });
        connect(retrograde, &QPushButton::clicked, this, [this] { applyManualImpulse(false); });
        return w;
    }

    QWidget* trajectoryViewerControls() {
        auto* w = new QWidget;
        auto* layout = new QVBoxLayout(w);
        auto* box = new QGroupBox("Trajectory playback in the shared universe");
        auto* form = new QFormLayout(box);
        auto* restart = new QPushButton("Restart selected trajectories");
        auto* previous = new QPushButton("Previous shared dt");
        auto* next = new QPushButton("Next shared dt");
        auto* unload = new QPushButton("Unload selected trajectories");
        auto* row = new QHBoxLayout;
        row->addWidget(restart); row->addWidget(previous); row->addWidget(next);
        form->addRow(row);
        form->addRow(unload);
        viewer_loop_ = new QCheckBox("Loop selected trajectories");
        viewer_loop_->setChecked(true);
        form->addRow(viewer_loop_);
        auto* note = new QLabel("Playback uses the bottom hub's dt, steps/frame, integrator, camera and global t. Leaving this mode unloads replay tracers and restores the prior universe state.");
        note->setWordWrap(true);
        form->addRow(note);
        layout->addWidget(box);
        layout->addStretch();
        connect(restart, &QPushButton::clicked, this, [this] { restartViewer(); });
        connect(previous, &QPushButton::clicked, this, [this] { stepViewer(-1.0); });
        connect(next, &QPushButton::clicked, this, [this] { stepViewer(1.0); });
        connect(unload, &QPushButton::clicked, this, [this] {
            if (table_) table_->clearSelection();
            viewer_path_ids_.clear();
            unloadViewerObjects(false);
            view_->update();
        });
        return w;
    }

    QWidget* reachabilityControls() {
        auto* w = new QWidget;
        auto* outer = new QVBoxLayout(w);
        outer->setContentsMargins(4, 4, 4, 4);

        auto* tabs = new QTabWidget;
        tabs->setDocumentMode(true);
        outer->addWidget(tabs);

        // ---------------- Setup ----------------
        auto* setup_scroll = new QScrollArea;
        setup_scroll->setWidgetResizable(true);
        setup_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        auto* setup = new QWidget;
        auto* setup_layout = new QVBoxLayout(setup);

        auto* source_form = new QFormLayout;
        tracer_source_ = new QComboBox;
        tracer_ref_body_ = new QComboBox;
        tracer_ref_body_->setToolTip("Gravity-producing central body used to validate and sample the source object's bound osculating orbit.");
        spawn_mode_ = new QComboBox;
        spawn_mode_->addItems({"Selected source state", "Distributed around source's full bound orbit"});
        initial_count_ = integerSpin(1, 200000, 1000);
        selected_position_variation_ = doubleSpin(0.0, 1.0e12, 0.0);
        selected_velocity_variation_ = doubleSpin(0.0, 1.0e7, 25.0);
        full_orbit_velocity_variation_ = doubleSpin(0.0, 1.0e7, 25.0);
        source_form->addRow("source object to replicate", tracer_source_);
        source_form->addRow("source-orbit central gravity body", tracer_ref_body_);
        source_form->addRow("initial spawning", spawn_mode_);
        source_form->addRow("initial tracers", initial_count_);

        selected_spawn_options_ = new QWidget;
        auto* selected_spawn_form = new QFormLayout(selected_spawn_options_);
        selected_spawn_form->setContentsMargins(12, 0, 0, 0);
        selected_spawn_form->addRow("position variation (m)", selected_position_variation_);
        selected_spawn_form->addRow("velocity variation (m/s)", selected_velocity_variation_);
        source_form->addRow(selected_spawn_options_);

        orbit_spawn_options_ = new QWidget;
        auto* orbit_spawn_form = new QFormLayout(orbit_spawn_options_);
        orbit_spawn_form->setContentsMargins(12, 0, 0, 0);
        orbit_spawn_form->addRow("full-orbit velocity variation (m/s)", full_orbit_velocity_variation_);
        source_form->addRow(orbit_spawn_options_);
        setup_layout->addWidget(section("Source and seeding", source_form));

        auto* target_form = new QFormLayout;
        target_frame_ = new QComboBox;
        target_frame_->addItems({"Inertial coordinates", "Selected reference object relative", "Target object relative"});
        target_frame_->setCurrentIndex(static_cast<int>(ReachTargetFrame2D::TargetBodyRelative));
        target_body_ = new QComboBox;
        target_ref_body_ = new QComboBox;
        target_distance_origin_ = new QComboBox;
        target_distance_origin_->addItems({"Target body center of gravity", "Target body surface"});
        target_distance_origin_->setCurrentIndex(static_cast<int>(ReachTargetDistanceOrigin2D::BodySurface));
        target_x_ = doubleSpin(-1.0e13, 1.0e13, 0.0);
        target_y_ = doubleSpin(-1.0e13, 1.0e13, 0.0);
        target_vx_ = doubleSpin(-1.0e8, 1.0e8, 0.0);
        target_vy_ = doubleSpin(-1.0e8, 1.0e8, 0.0);
        position_tolerance_ = doubleSpin(1.0, 1.0e10, 1.0e6);
        velocity_tolerance_ = doubleSpin(1.0, 1.0e7, 1000.0);
        require_velocity_ = new QCheckBox("Require target velocity window");
        max_days_ = doubleSpin(0.001, 1.0e5, 5.0);
        max_dv_ = doubleSpin(0.0, 1.0e7, 2000.0);
        target_form->addRow("target coordinate frame", target_frame_);

        target_body_options_ = new QWidget;
        auto* target_body_form = new QFormLayout(target_body_options_);
        target_body_form->setContentsMargins(12, 0, 0, 0);
        target_body_form->addRow("moving target object", target_body_);
        target_body_form->addRow("position distance measured from", target_distance_origin_);
        target_form->addRow(target_body_options_);

        target_reference_options_ = new QWidget;
        auto* target_reference_form = new QFormLayout(target_reference_options_);
        target_reference_form->setContentsMargins(12, 0, 0, 0);
        target_reference_form->addRow("selected reference object", target_ref_body_);
        target_form->addRow(target_reference_options_);

        target_offset_options_ = new QWidget;
        auto* target_offset_form = new QFormLayout(target_offset_options_);
        target_offset_form->setContentsMargins(12, 0, 0, 0);
        target_offset_form->addRow("target/offset x (m)", target_x_);
        target_offset_form->addRow("target/offset y (m)", target_y_);
        target_offset_form->addRow("target/offset vx (m/s)", target_vx_);
        target_offset_form->addRow("target/offset vy (m/s)", target_vy_);
        target_form->addRow(target_offset_options_);
        target_form->addRow("position tolerance (m)", position_tolerance_);
        target_form->addRow(require_velocity_);
        velocity_window_options_ = new QWidget;
        auto* velocity_form = new QFormLayout(velocity_window_options_);
        velocity_form->setContentsMargins(12, 0, 0, 0);
        velocity_form->addRow("velocity tolerance (m/s)", velocity_tolerance_);
        target_form->addRow(velocity_window_options_);
        target_form->addRow("search duration (days)", max_days_);
        target_form->addRow("total Δv budget (m/s)", max_dv_);
        setup_layout->addWidget(section("Target and search limits", target_form));

        auto* resolution_content = new QWidget;
        auto* resolution_form = new QFormLayout(resolution_content);
        cell_global_ = doubleSpin(1.0, 1.0e10, 5.0e6);
        cell_local_ = doubleSpin(1.0, 1.0e10, 5.0e5);
        local_influence_radius_ = doubleSpin(1.0, 1.0e13, 1.0e8);
        encounter_influence_radius_ = doubleSpin(1.0, 1.0e13, 2.5e7);
        resolution_form->addRow("global phase position cell (m)", cell_global_);
        resolution_form->addRow("local phase position cell (m)", cell_local_);
        resolution_form->addRow("local-resolution distance threshold (m)", local_influence_radius_);
        resolution_form->addRow("encounter-resolution distance threshold (m)", encounter_influence_radius_);
        setup_layout->addWidget(expandable("Advanced region resolution", resolution_content, false));
        setup_layout->addStretch();
        setup_scroll->setWidget(setup);
        tabs->addTab(setup_scroll, "Setup");

        // ---------------- Propulsion ----------------
        auto* propulsion_scroll = new QScrollArea;
        propulsion_scroll->setWidgetResizable(true);
        propulsion_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        auto* propulsion = new QWidget;
        auto* propulsion_layout = new QVBoxLayout(propulsion);

        auto* mode_form = new QFormLayout;
        search_mode_ = new QComboBox;
        search_mode_->addItems({"Discrete / impulsive adaptive search", "Continuous-thrust boundary search"});
        burn_chance_ = doubleSpin(0.0, 1.0, 0.03, 4);
        burn_chance_->setToolTip("Base proposal probability over one local orbit. Event ramps only add probability above this floor.");
        direction_mode_ = new QComboBox;
        direction_mode_->addItems({"Prograde / retrograde directions", "Any direction"});
        direction_mode_->setCurrentIndex(1);
        allow_prograde_ = new QCheckBox("Allow prograde proposals");
        allow_prograde_->setChecked(true);
        allow_retrograde_ = new QCheckBox("Allow retrograde proposals");
        allow_retrograde_->setChecked(true);
        direction_samples_ = integerSpin(2, 360, 16);
        mode_form->addRow("tracer propulsion mode", search_mode_);
        mode_form->addRow("base random proposal chance per orbit", burn_chance_);
        mode_form->addRow("direction policy", direction_mode_);

        proretro_options_ = new QWidget;
        auto* proretro_layout = new QVBoxLayout(proretro_options_);
        proretro_layout->setContentsMargins(12, 0, 0, 0);
        proretro_layout->addWidget(allow_prograde_);
        proretro_layout->addWidget(allow_retrograde_);
        mode_form->addRow(proretro_options_);

        angle_options_ = new QWidget;
        auto* angle_form = new QFormLayout(angle_options_);
        angle_form->setContentsMargins(12, 0, 0, 0);
        angle_form->addRow("directions around 360°", direction_samples_);
        mode_form->addRow(angle_options_);
        propulsion_layout->addWidget(section("Common tracer behavior", mode_form));

        discrete_options_ = new QWidget;
        auto* discrete_form = new QFormLayout(discrete_options_);
        minimum_delta_v_ = doubleSpin(0.0, 1.0e7, 0.0);
        delta_v_step_ = doubleSpin(0.01, 1.0e6, 50.0);
        max_burns_ = integerSpin(0, 100, 6);
        auto_local_burn_step_ = new QCheckBox("Auto-reduce burn step in local/encounter regions");
        auto_local_burn_step_->setChecked(true);
        discrete_form->addRow("minimum Δv per burn (m/s)", minimum_delta_v_);
        discrete_form->addRow("allowed Δv step (m/s)", delta_v_step_);
        discrete_form->addRow("maximum burns", max_burns_);
        discrete_form->addRow(auto_local_burn_step_);
        auto* discrete_box = new QGroupBox("Discrete burn options");
        auto* discrete_box_layout = new QVBoxLayout(discrete_box);
        discrete_box_layout->addWidget(discrete_options_);
        propulsion_layout->addWidget(discrete_box);

        continuous_options_ = new QWidget;
        auto* continuous_form = new QFormLayout(continuous_options_);
        lock_continuous_accel_ = new QCheckBox("Lock every tracer to one acceleration magnitude");
        lock_continuous_accel_->setChecked(true);
        continuous_accel_fixed_ = doubleSpin(0.0, 1000.0, 0.001, 7);
        continuous_accel_min_ = doubleSpin(0.0, 1000.0, 0.0005, 7);
        continuous_accel_max_ = doubleSpin(0.0, 1000.0, 0.002, 7);
        continuous_accel_step_ = doubleSpin(1.0e-9, 1000.0, 0.0005, 7);
        continuous_direction_policy_ = new QComboBox;
        continuous_direction_policy_->addItems({"Lock steering law / direction", "Re-select on entering a new gravity field", "Allow direction re-selection every step"});
        continuous_form->addRow(lock_continuous_accel_);
        fixed_accel_options_ = new QWidget;
        auto* fixed_form = new QFormLayout(fixed_accel_options_);
        fixed_form->setContentsMargins(12, 0, 0, 0);
        fixed_form->addRow("fixed acceleration (m/s²)", continuous_accel_fixed_);
        continuous_form->addRow(fixed_accel_options_);
        stepped_accel_options_ = new QWidget;
        auto* stepped_form = new QFormLayout(stepped_accel_options_);
        stepped_form->setContentsMargins(12, 0, 0, 0);
        stepped_form->addRow("minimum acceleration (m/s²)", continuous_accel_min_);
        stepped_form->addRow("maximum acceleration (m/s²)", continuous_accel_max_);
        stepped_form->addRow("acceleration step (m/s²)", continuous_accel_step_);
        continuous_form->addRow(stepped_accel_options_);
        continuous_form->addRow("direction changes", continuous_direction_policy_);
        auto* continuous_box = new QGroupBox("Continuous-thrust options");
        auto* continuous_box_layout = new QVBoxLayout(continuous_box);
        continuous_box_layout->addWidget(continuous_options_);
        propulsion_layout->addWidget(continuous_box);

        auto* branch_form = new QFormLayout;
        children_on_ = new QCheckBox("Adaptive child spawning");
        children_on_->setChecked(true);
        children_count_ = integerSpin(1, 64, 3);
        each_delta_v_step_ = new QCheckBox("Create one child at every available Δv magnitude");
        branch_form->addRow(children_on_);
        child_options_ = new QWidget;
        auto* child_form = new QFormLayout(child_options_);
        child_form->setContentsMargins(12, 0, 0, 0);
        child_form->addRow("child direction/action count", children_count_);
        child_form->addRow(each_delta_v_step_);
        branch_form->addRow(child_options_);
        propulsion_layout->addWidget(section("Branching", branch_form));

        auto* color_legend = new QLabel("Tracer color uses remaining Δv only: white → yellow → orange → red → pink/purple as the budget is depleted.");
        color_legend->setWordWrap(true);
        propulsion_layout->addWidget(color_legend);
        propulsion_layout->addStretch();
        propulsion_scroll->setWidget(propulsion);
        tabs->addTab(propulsion_scroll, "Propulsion");

        // ---------------- Guidance ----------------
        auto* guidance_scroll = new QScrollArea;
        guidance_scroll->setWidgetResizable(true);
        guidance_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        auto* guidance = new QWidget;
        auto* guidance_layout = new QVBoxLayout(guidance);
        auto* guidance_select_form = new QFormLayout;
        bias_mode_ = new QComboBox;
        bias_mode_->addItems({"Unbiased exploration", "Periapsis + apoapsis events", "Encounter + moving-target events", "Mixed event-aware exploration"});
        bias_mode_->setCurrentIndex(3);
        guidance_select_form->addRow("proposal guidance", bias_mode_);
        guidance_layout->addWidget(section("Guidance mode", guidance_select_form));

        guidance_options_ = new QWidget;
        auto* guidance_options_layout = new QVBoxLayout(guidance_options_);
        guidance_options_layout->setContentsMargins(0, 0, 0, 0);
        auto* basic_form = new QFormLayout;
        event_guidance_strength_ = doubleSpin(0.0, 1.0, 0.65, 3);
        guided_direction_fraction_ = doubleSpin(0.0, 1.0, 0.65, 3);
        burn_cooldown_ = doubleSpin(0.0, 1.0e9, 300.0);
        non_event_reserve_ = doubleSpin(0.0, 1.0, 0.50, 3);
        non_event_burn_cap_ = doubleSpin(0.0, 1.0, 0.15, 3);
        basic_form->addRow("maximum event probability boost", event_guidance_strength_);
        basic_form->addRow("event-guided direction share", guided_direction_fraction_);
        basic_form->addRow("proposal cooldown (s)", burn_cooldown_);
        discrete_guidance_options_ = new QWidget;
        auto* discrete_guidance_form = new QFormLayout(discrete_guidance_options_);
        discrete_guidance_form->setContentsMargins(12, 0, 0, 0);
        discrete_guidance_form->addRow("non-event Δv reserve fraction", non_event_reserve_);
        discrete_guidance_form->addRow("non-event max burn fraction", non_event_burn_cap_);
        basic_form->addRow(discrete_guidance_options_);
        guidance_options_layout->addWidget(section("Basic event behavior", basic_form));

        orbital_guidance_options_ = new QWidget;
        auto* orbital_form = new QFormLayout(orbital_guidance_options_);
        event_window_fraction_ = doubleSpin(0.001, 0.5, 0.04, 4);
        orbital_form->addRow("strict apsis event window fraction", event_window_fraction_);
        auto* orbital_box = new QGroupBox("Apsis events");
        auto* orbital_box_layout = new QVBoxLayout(orbital_box);
        orbital_box_layout->addWidget(orbital_guidance_options_);
        guidance_options_layout->addWidget(orbital_box);

        encounter_guidance_options_ = new QWidget;
        auto* encounter_form = new QFormLayout(encounter_guidance_options_);
        gravity_significance_ = doubleSpin(0.0, 1.0, 0.40, 3);
        gravity_switch_ratio_ = doubleSpin(1.0, 100.0, 1.25, 3);
        target_window_horizon_ = doubleSpin(0.0, 1.0e9, 21600.0);
        target_window_multiplier_ = doubleSpin(1.0, 1.0e6, 5.0, 2);
        encounter_radius_multiplier_ = doubleSpin(0.0, 1.0e6, 25.0, 2);
        encounter_form->addRow("gravity significance vs strongest", gravity_significance_);
        encounter_form->addRow("gravity-well switch ratio", gravity_switch_ratio_);
        encounter_form->addRow("moving-target look-ahead (s)", target_window_horizon_);
        encounter_form->addRow("target-window tolerance multiplier", target_window_multiplier_);
        encounter_form->addRow("encounter distance (body radii)", encounter_radius_multiplier_);
        auto* encounter_box = new QGroupBox("Encounter and moving-target events");
        auto* encounter_box_layout = new QVBoxLayout(encounter_box);
        encounter_box_layout->addWidget(encounter_guidance_options_);
        guidance_options_layout->addWidget(encounter_box);

        auto* advanced_content = new QWidget;
        auto* advanced_form = new QFormLayout(advanced_content);
        event_ramp_width_ = doubleSpin(0.001, 1.0, 0.30, 4);
        event_ramp_sharpness_ = doubleSpin(0.5, 12.0, 2.5, 2);
        event_ramp_before_ = doubleSpin(0.05, 10.0, 1.0, 2);
        event_ramp_after_ = doubleSpin(0.05, 10.0, 0.55, 2);
        periapsis_weight_ = doubleSpin(0.0, 5.0, 1.0, 2);
        apoapsis_weight_ = doubleSpin(0.0, 5.0, 0.9, 2);
        encounter_weight_ = doubleSpin(0.0, 5.0, 0.8, 2);
        target_weight_ = doubleSpin(0.0, 5.0, 0.8, 2);
        advanced_form->addRow("ramp width fraction", event_ramp_width_);
        advanced_form->addRow("ramp sharpness", event_ramp_sharpness_);
        advanced_form->addRow("approach-side width multiplier", event_ramp_before_);
        advanced_form->addRow("post-event width multiplier", event_ramp_after_);
        orbital_advanced_options_ = new QWidget;
        auto* orbital_advanced_form = new QFormLayout(orbital_advanced_options_);
        orbital_advanced_form->setContentsMargins(12, 0, 0, 0);
        orbital_advanced_form->addRow("periapsis weight", periapsis_weight_);
        orbital_advanced_form->addRow("apoapsis weight", apoapsis_weight_);
        advanced_form->addRow(orbital_advanced_options_);
        encounter_advanced_options_ = new QWidget;
        auto* encounter_advanced_form = new QFormLayout(encounter_advanced_options_);
        encounter_advanced_form->setContentsMargins(12, 0, 0, 0);
        encounter_advanced_form->addRow("encounter weight", encounter_weight_);
        encounter_advanced_form->addRow("moving-target weight", target_weight_);
        advanced_form->addRow(encounter_advanced_options_);
        event_advanced_options_ = expandable("Advanced smooth-ramp options", advanced_content, false);
        guidance_options_layout->addWidget(event_advanced_options_);
        guidance_layout->addWidget(guidance_options_);
        guidance_layout->addStretch();
        guidance_scroll->setWidget(guidance);
        tabs->addTab(guidance_scroll, "Guidance");

        // ---------------- Pruning ----------------
        auto* pruning_scroll = new QScrollArea;
        pruning_scroll->setWidgetResizable(true);
        pruning_scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        auto* pruning = new QWidget;
        auto* pruning_layout = new QVBoxLayout(pruning);
        auto* pruning_form = new QFormLayout;
        density_eval_ = new QCheckBox("Enable density-triggered evaluation");
        density_eval_->setChecked(true);
        duplicate_remove_ = new QCheckBox("Remove locally duplicate/redundant trajectories");
        duplicate_remove_->setChecked(true);
        energy_lock_remove_ = new QCheckBox("Remove out-of-Δv energy-locked trajectories");
        energy_lock_remove_->setChecked(true);
        boundary_remove_ = new QCheckBox("Remove continuous reachable-set interior trajectories");
        boundary_remove_->setChecked(true);
        impact_terminate_ = new QCheckBox("Terminate on physical-body impact");
        impact_terminate_->setChecked(true);
        success_terminate_ = new QCheckBox("Terminate and archive immediately on target success");
        success_terminate_->setChecked(true);
        density_threshold_ = integerSpin(2, 100000, 12);
        pruning_form->addRow(density_eval_);
        density_options_ = new QWidget;
        auto* density_form = new QFormLayout(density_options_);
        density_form->setContentsMargins(12, 0, 0, 0);
        density_form->addRow("cell density evaluation threshold", density_threshold_);
        pruning_form->addRow(density_options_);
        pruning_form->addRow(duplicate_remove_);
        pruning_form->addRow(energy_lock_remove_);
        pruning_form->addRow(boundary_remove_);
        pruning_form->addRow(impact_terminate_);
        pruning_form->addRow(success_terminate_);
        pruning_layout->addWidget(section("Pruning and termination", pruning_form));
        pruning_layout->addStretch();
        pruning_scroll->setWidget(pruning);
        tabs->addTab(pruning_scroll, "Pruning");

        // ---------------- Run ----------------
        auto* run = new QWidget;
        auto* run_layout = new QVBoxLayout(run);
        calculate_first_ = new QCheckBox("Calculate first, then display (unchecked = live)");
        calculate_first_->setChecked(true);
        auto* run_buttons = new QHBoxLayout;
        auto* run_button = new QPushButton("Run from current global t");
        auto* stop_button = new QPushButton("Stop");
        run_buttons->addWidget(run_button);
        run_buttons->addWidget(stop_button);
        progress_ = new QProgressBar;
        run_status_ = new QLabel("Idle");
        log_ = new QTextEdit;
        log_->setReadOnly(true);
        run_layout->addWidget(calculate_first_);
        run_layout->addLayout(run_buttons);
        run_layout->addWidget(progress_);
        run_layout->addWidget(run_status_);
        run_layout->addWidget(log_, 1);
        tabs->addTab(run, "Run");

        connect(target_body_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { setTargetObject(); });
        connect(tracer_source_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
            if (!tracer_ref_body_ || tracer_source_->currentIndex() < 0) return;
            const int source = tracer_source_->currentData().toInt();
            const int anchor = app_.universe.strongestGravitySourceIndexFor(source);
            const int index = tracer_ref_body_->findData(anchor);
            if (index >= 0) tracer_ref_body_->setCurrentIndex(index);
        });
        connect(search_mode_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { updateModeVisibility(); });
        connect(spawn_mode_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { updateModeVisibility(); });
        connect(direction_mode_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { updateModeVisibility(); });
        connect(lock_continuous_accel_, &QCheckBox::toggled, this, [this](bool) { updateModeVisibility(); });
        connect(children_on_, &QCheckBox::toggled, this, [this](bool) { updateModeVisibility(); });
        connect(require_velocity_, &QCheckBox::toggled, this, [this](bool) { updateModeVisibility(); });
        connect(target_frame_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { updateModeVisibility(); });
        connect(target_distance_origin_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
            if (target_distance_origin_->currentIndex() == static_cast<int>(ReachTargetDistanceOrigin2D::BodySurface)) {
                target_x_->setValue(0.0); target_y_->setValue(0.0);
            }
            updateModeVisibility();
        });
        connect(density_eval_, &QCheckBox::toggled, this, [this](bool) { updateModeVisibility(); });
        connect(bias_mode_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { updateModeVisibility(); });
        connect(run_button, &QPushButton::clicked, this, [this] { runSearch(); });
        connect(stop_button, &QPushButton::clicked, this, [this] { cancel_.store(true); });
        updateModeVisibility();
        return w;
    }

    QWidget* sharedHub() {
        auto* frame = new QFrame;
        frame->setObjectName("SharedHub");
        frame->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        frame->setMinimumHeight(104);
        frame->setMaximumHeight(118);

        auto* outer = new QVBoxLayout(frame);
        outer->setContentsMargins(7, 5, 7, 5);
        outer->setSpacing(0);

        auto* scroll = new QScrollArea;
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setWidgetResizable(false);
        scroll->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        scroll->setFixedHeight(96);

        auto* content = new QWidget;
        content->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        auto* grid = new QGridLayout(content);
        grid->setContentsMargins(2, 1, 2, 1);
        grid->setHorizontalSpacing(6);
        grid->setVerticalSpacing(3);

        auto* play = new QPushButton("Play / Pause");
        auto* step = new QPushButton("Step");
        auto* clear_trails = new QPushButton("Clear trails");
        auto* center = new QPushButton("Center selected");
        auto* fit = new QPushButton("Fit all");

        hub_time_ = doubleSpin(0.0, 1.0e12, app_.universe.timeS(), 3);
        hub_dt_ = doubleSpin(0.001, 1.0e7, app_.dt, 3);
        hub_local_dt_ = doubleSpin(0.001, 1.0e7, app_.local_dt, 3);
        hub_steps_per_frame_ = integerSpin(1, 10000, app_.steps_per_frame);
        hub_integrator_ = new QComboBox;
        hub_integrator_->addItems({"Symplectic Euler", "Velocity Verlet", "RK4"});
        hub_integrator_->setCurrentIndex(static_cast<int>(app_.method));
        hub_mpp_ = doubleSpin(1.0, 1.0e15, app_.meters_per_pixel, 2);

        hub_time_->setFixedWidth(120);
        hub_dt_->setFixedWidth(88);
        hub_local_dt_->setFixedWidth(88);
        hub_steps_per_frame_->setFixedWidth(72);
        hub_integrator_->setFixedWidth(125);
        hub_mpp_->setFixedWidth(112);

        hub_labels_ = new QCheckBox("Labels"); hub_labels_->setChecked(app_.labels);
        hub_trails_ = new QCheckBox("Trails"); hub_trails_->setChecked(app_.trails);
        hub_barycenter_ = new QCheckBox("Barycenter"); hub_barycenter_->setChecked(app_.barycenter_marker);
        hub_true_sizes_ = new QCheckBox("True sizes"); hub_true_sizes_->setChecked(app_.true_sizes);
        hub_follow_ = new QCheckBox("Follow selected");
        hub_corotating_ = new QCheckBox("Co-rotating");

        trail_ref_body_ = new QComboBox;
        corot_origin_ = new QComboBox;
        corot_axis_ = new QComboBox;
        trail_ref_body_->setFixedWidth(125);
        corot_origin_->setFixedWidth(115);
        corot_axis_->setFixedWidth(115);

        auto labeled = [](const QString& text, QWidget* widget) {
            auto* group = new QWidget;
            group->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
            auto* layout = new QVBoxLayout(group);
            layout->setContentsMargins(0, 0, 0, 0);
            layout->setSpacing(1);
            auto* label = new QLabel(text);
            label->setObjectName("HubLabel");
            label->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
            layout->addWidget(label);
            layout->addWidget(widget);
            return group;
        };

        int c = 0;
        grid->addWidget(play, 0, c++);
        grid->addWidget(step, 0, c++);
        grid->addWidget(labeled("Global t (s)", hub_time_), 0, c++);
        grid->addWidget(labeled("dt (s)", hub_dt_), 0, c++);

        auto* local_group = labeled("Local dt (s)", hub_local_dt_);
        local_group->setObjectName("LocalDtHubGroup");
        local_dt_label_ = local_group->findChild<QLabel*>();
        grid->addWidget(local_group, 0, c++);

        grid->addWidget(labeled("Steps/frame", hub_steps_per_frame_), 0, c++);
        grid->addWidget(labeled("Integrator", hub_integrator_), 0, c++);
        grid->addWidget(labeled("Meters/pixel", hub_mpp_), 0, c++);
        grid->addWidget(fit, 0, c++);

        c = 0;
        grid->addWidget(clear_trails, 1, c++);
        grid->addWidget(hub_labels_, 1, c++);
        grid->addWidget(hub_trails_, 1, c++);
        grid->addWidget(labeled("Trail reference", trail_ref_body_), 1, c++);
        grid->addWidget(hub_barycenter_, 1, c++);
        grid->addWidget(hub_true_sizes_, 1, c++);
        grid->addWidget(center, 1, c++);
        grid->addWidget(hub_follow_, 1, c++);
        grid->addWidget(hub_corotating_, 1, c++);
        grid->addWidget(labeled("Co-rotating origin", corot_origin_), 1, c++);
        grid->addWidget(labeled("Axis body", corot_axis_), 1, c++);

        content->adjustSize();
        scroll->setWidget(content);
        outer->addWidget(scroll);

        connect(play, &QPushButton::clicked, this, [this] {
            if (running_reachability_) return;
            if (app_.mode == WorkspaceMode::TrajectoryViewer) {
                viewer_playing_ = !viewer_playing_;
                app_.universe.paused = true;
            } else app_.universe.paused = !app_.universe.paused;
        });
        connect(step, &QPushButton::clicked, this, [this] {
            if (running_reachability_) return;
            if (app_.mode == WorkspaceMode::TrajectoryViewer) stepViewer(1.0);
            else {
                app_.universe.propagate(app_.dt, app_.method);
                updateGlobalTimeDisplay();
                refresh();
            }
        });
        connect(clear_trails, &QPushButton::clicked, this, [this] { for (auto& o : app_.universe.objects()) o->clearTrail(); refresh(); });
        connect(hub_time_, &QDoubleSpinBox::editingFinished, this, [this] {
            if (running_reachability_) return;
            const double target = hub_time_->value();
            if (app_.mode == WorkspaceMode::TrajectoryViewer) seekViewerEpoch(target);
            else seekSandboxEpoch(target);
        });
        connect(hub_dt_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double x) { app_.dt = x; });
        connect(hub_local_dt_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double x) { app_.local_dt = x; });
        connect(hub_steps_per_frame_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int x) { app_.steps_per_frame = x; });
        connect(hub_integrator_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int x) { app_.method = static_cast<PropagationMethod>(x); });
        connect(hub_mpp_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double x) { app_.meters_per_pixel = x; refresh(); });
        connect(hub_labels_, &QCheckBox::toggled, this, [this](bool x) { app_.labels = x; refresh(); });
        connect(hub_trails_, &QCheckBox::toggled, this, [this](bool x) { app_.trails = x; refresh(); });
        connect(hub_barycenter_, &QCheckBox::toggled, this, [this](bool x) { app_.barycenter_marker = x; refresh(); });
        connect(hub_true_sizes_, &QCheckBox::toggled, this, [this](bool x) { app_.true_sizes = x; refresh(); });
        connect(center, &QPushButton::clicked, this, [this] { centerSelected(); });
        connect(hub_follow_, &QCheckBox::toggled, this, [this](bool x) { app_.follow_selected = x; if (x) centerSelected(); });
        connect(hub_corotating_, &QCheckBox::toggled, this, [this](bool x) { app_.corotating_frame = x; app_.center = {0,0}; refresh(); });
        connect(corot_origin_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { app_.corot_origin_index = corot_origin_->currentData().toInt(); app_.center = {0,0}; refresh(); });
        connect(corot_axis_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { app_.corot_axis_index = corot_axis_->currentData().toInt(); app_.center = {0,0}; refresh(); });
        connect(trail_ref_body_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) { app_.trail_reference_index = trail_ref_body_->currentData().toInt(); refresh(); });
        connect(fit, &QPushButton::clicked, this, [this] { autoFit(); refresh(); });
        return frame;
    }

    QWidget* resultsTab() {
        auto* w = new QWidget;
        auto* layout = new QVBoxLayout(w);
        auto* row = new QHBoxLayout;
        auto* view = new QPushButton("Open selected in trajectory viewer");
        auto* nearby = new QPushButton("Find calculated nearby tracers");
        auto* refine = new QPushButton("Resample / optimize selected");
        auto* pairs = new QPushButton("Refine selected pairs");
        auto* select_all = new QPushButton("Select all");
        auto* remove_selected = new QPushButton("Remove selected from archive");
        auto* clear = new QPushButton("Clear trajectory archive");
        row->addWidget(view); row->addWidget(nearby); row->addWidget(refine); row->addWidget(pairs);
        row->addWidget(select_all); row->addWidget(remove_selected); row->addStretch(); row->addWidget(clear);
        layout->addLayout(row);
        table_ = new QTableWidget;
        table_->setColumnCount(15);
        table_->setHorizontalHeaderLabels({"ID","Success","Cluster","Family","Class","Miss km","Rel speed","Δv used","Δv left","Time d","Burns","Burn guidance","Generation","Parent","Source"});
        table_->setSelectionBehavior(QAbstractItemView::SelectRows);
        table_->setSelectionMode(QAbstractItemView::ExtendedSelection);
        table_->setSortingEnabled(true);
        table_->horizontalHeader()->setStretchLastSection(true);
        layout->addWidget(table_);
        connect(view, &QPushButton::clicked, this, [this] { loadSelected(); });
        connect(nearby, &QPushButton::clicked, this, [this] { showNearby(); });
        connect(refine, &QPushButton::clicked, this, [this] { refineSelected(false); });
        connect(pairs, &QPushButton::clicked, this, [this] { refineSelected(true); });
        connect(select_all, &QPushButton::clicked, table_, &QTableWidget::selectAll);
        connect(remove_selected, &QPushButton::clicked, this, [this] { removeSelectedArchivePaths(); });
        connect(clear, &QPushButton::clicked, this, [this] {
            unloadViewerObjects(false);
            live_ = {};
            archive_.clear(); displayed_.clear();
            archive_start_bodies_.clear(); archive_start_states_.clear(); archive_problems_.clear();
            archive_next_id_ = 1;
            updateTable();
            view_->update();
        });
        connect(table_, &QTableWidget::cellDoubleClicked, this, [this](int, int) { loadSelected(); });
        return w;
    }

    void updateModeVisibility() {
        if (!search_mode_) return;
        const bool continuous = search_mode_->currentIndex() == 1;
        const bool selected_state = spawn_mode_ && spawn_mode_->currentIndex() == 0;
        const bool arbitrary_directions = direction_mode_ && direction_mode_->currentIndex() == 1;
        const bool children = children_on_ && children_on_->isChecked();
        const bool fixed_accel = lock_continuous_accel_ && lock_continuous_accel_->isChecked();
        const int target_frame = target_frame_ ? target_frame_->currentIndex() : 0;
        const bool target_surface = target_distance_origin_ &&
            target_distance_origin_->currentIndex() == static_cast<int>(ReachTargetDistanceOrigin2D::BodySurface);
        const int bias = bias_mode_ ? bias_mode_->currentIndex() : 0;
        const bool orbital_guidance = bias == static_cast<int>(ReachBiasMode2D::OrbitalEvents) ||
                                      bias == static_cast<int>(ReachBiasMode2D::Mixed);
        const bool encounter_guidance = bias == static_cast<int>(ReachBiasMode2D::EncounterTarget) ||
                                        bias == static_cast<int>(ReachBiasMode2D::Mixed);

        // Hide settings that are not meaningful under the current choices.
        if (selected_spawn_options_) selected_spawn_options_->setVisible(selected_state);
        if (orbit_spawn_options_) orbit_spawn_options_->setVisible(!selected_state);
        if (target_body_options_) target_body_options_->setVisible(target_frame == static_cast<int>(ReachTargetFrame2D::TargetBodyRelative));
        if (target_reference_options_) target_reference_options_->setVisible(target_frame == static_cast<int>(ReachTargetFrame2D::ReferenceBodyRelative));
        if (target_offset_options_) target_offset_options_->setVisible(
            target_frame != static_cast<int>(ReachTargetFrame2D::TargetBodyRelative) || !target_surface);
        if (velocity_window_options_) velocity_window_options_->setVisible(require_velocity_ && require_velocity_->isChecked());
        if (child_options_) child_options_->setVisible(children);
        if (discrete_options_) discrete_options_->parentWidget()->setVisible(!continuous);
        if (continuous_options_) continuous_options_->parentWidget()->setVisible(continuous);
        if (fixed_accel_options_) fixed_accel_options_->setVisible(continuous && fixed_accel);
        if (stepped_accel_options_) stepped_accel_options_->setVisible(continuous && !fixed_accel);
        if (proretro_options_) proretro_options_->setVisible(!arbitrary_directions);
        if (angle_options_) angle_options_->setVisible(arbitrary_directions);
        if (guidance_options_) guidance_options_->setVisible(bias != static_cast<int>(ReachBiasMode2D::None));
        if (discrete_guidance_options_) discrete_guidance_options_->setVisible(!continuous);
        if (orbital_guidance_options_) orbital_guidance_options_->parentWidget()->setVisible(orbital_guidance);
        if (encounter_guidance_options_) encounter_guidance_options_->parentWidget()->setVisible(encounter_guidance);
        if (orbital_advanced_options_) orbital_advanced_options_->setVisible(orbital_guidance);
        if (encounter_advanced_options_) encounter_advanced_options_->setVisible(encounter_guidance);
        if (density_options_) density_options_->setVisible(density_eval_ && density_eval_->isChecked());
        if (boundary_remove_) boundary_remove_->setVisible(continuous);
        if (each_delta_v_step_) each_delta_v_step_->setVisible(children && !continuous);

        // Remaining controls stay enabled whenever visible.
        if (children_count_) children_count_->setEnabled(children);
        if (velocity_tolerance_) velocity_tolerance_->setEnabled(require_velocity_ && require_velocity_->isChecked());
    }

    void updateHubForMode() {
        if (!hub_local_dt_) return;
        QWidget* group = hub_local_dt_->parentWidget();
        if (group) group->setVisible(app_.mode == WorkspaceMode::Reachability);
        if (hub_time_) hub_time_->setEnabled(!running_reachability_);
    }

    UniverseRuntimeSnapshot captureSnapshot() const {
        UniverseRuntimeSnapshot snapshot;
        snapshot.time_s = app_.universe.timeS();
        snapshot.paused = app_.universe.paused;
        snapshot.collisions_enabled = app_.universe.collisionsEnabled;
        snapshot.selected_index = app_.universe.selectedIndex();
        snapshot.objects.reserve(app_.universe.objects().size());
        for (const auto& object : app_.universe.objects()) {
            snapshot.objects.push_back({object->name(), object->position(), object->velocity(), object->trail(),
                                        object->isVisible(), object->continuousBurnEnabled(), object->continuousBurnAccelerationMps2()});
        }
        return snapshot;
    }

    void restoreSnapshot(const UniverseRuntimeSnapshot& snapshot) {
        removeReplayObjects();
        for (const auto& state : snapshot.objects) {
            auto it = std::find_if(app_.universe.objects().begin(), app_.universe.objects().end(),
                                   [&](const auto& object) { return object->name() == state.name; });
            if (it == app_.universe.objects().end()) continue;
            (*it)->setPosition(state.position);
            (*it)->setVelocity(state.velocity);
            (*it)->setTrail(state.trail);
            (*it)->setVisible(state.visible);
            (*it)->setContinuousBurnEnabled(state.continuous_burn);
            (*it)->setContinuousBurnAccelerationMps2(state.continuous_accel);
        }
        app_.universe.setTimeS(snapshot.time_s);
        app_.universe.paused = snapshot.paused;
        app_.universe.collisionsEnabled = snapshot.collisions_enabled;
        if (!app_.universe.objects().empty())
            app_.universe.selectIndex(std::clamp(snapshot.selected_index, 0, static_cast<int>(app_.universe.objects().size()) - 1));
        rebuildObjects();
        updateGlobalTimeDisplay();
    }

    void captureBaseline() {
        app_.universe.setTimeS(0.0);
        baseline_ = captureSnapshot();
        baseline_.time_s = 0.0;
        have_baseline_ = true;
        updateGlobalTimeDisplay();
    }

    void updateGlobalTimeDisplay() {
        if (!hub_time_) return;
        QSignalBlocker block(hub_time_);
        hub_time_->setValue(app_.universe.timeS());
    }

    void applyRecordedImpulse(const TimedImpulse& event) {
        auto it = std::find_if(app_.universe.objects().begin(), app_.universe.objects().end(),
                               [&](const auto& object) { return object->name() == event.object_name; });
        if (it != app_.universe.objects().end()) (*it)->setVelocity((*it)->velocity() + event.delta_v);
    }

    void seekSandboxEpoch(double target_time) {
        if (!have_baseline_) captureBaseline();
        const bool paused = app_.universe.paused;
        restoreSnapshot(baseline_);
        app_.universe.paused = true;
        std::vector<TimedImpulse> events = timed_impulses_;
        std::sort(events.begin(), events.end(), [](const TimedImpulse& a, const TimedImpulse& b) { return a.time_s < b.time_s; });
        double current = 0.0;
        const double seek_step = std::max(1.0, app_.dt);
        auto propagateTo = [&](double end) {
            while (current + EPS < end) {
                const double h = std::min(seek_step, end - current);
                app_.universe.propagate(h, app_.method);
                current += h;
            }
        };
        for (const auto& event : events) {
            if (event.time_s > target_time + EPS) break;
            propagateTo(event.time_s);
            applyRecordedImpulse(event);
        }
        propagateTo(std::max(0.0, target_time));
        app_.universe.setTimeS(std::max(0.0, target_time));
        app_.universe.paused = paused;
        updateGlobalTimeDisplay();
        refresh();
    }

    void applyManualImpulse(bool prograde) {
        auto* object = app_.universe.selected();
        if (!object) return;
        timed_impulses_.erase(std::remove_if(timed_impulses_.begin(), timed_impulses_.end(),
                                             [&](const TimedImpulse& e) { return e.time_s > app_.universe.timeS() + EPS; }),
                              timed_impulses_.end());
        const Vec2 before = object->velocity();
        const std::string name = object->name();
        if (!app_.universe.applyImpulsiveBurnToSelected(app_.impulse_m_s, prograde)) return;
        timed_impulses_.push_back({app_.universe.timeS(), name, object->velocity() - before});
        refresh();
    }

    Vec2 displayPoint(Vec2 r) const {
        if (!app_.corotating_frame) return r;
        const auto& objects = app_.universe.objects();
        if (app_.corot_origin_index < 0 || app_.corot_axis_index < 0 ||
            app_.corot_origin_index >= static_cast<int>(objects.size()) ||
            app_.corot_axis_index >= static_cast<int>(objects.size()) ||
            app_.corot_origin_index == app_.corot_axis_index) return r;
        const Vec2 origin = objects[app_.corot_origin_index]->position();
        const Vec2 axis = objects[app_.corot_axis_index]->position() - origin;
        return rotateViewPoint(r - origin, -std::atan2(axis.y, axis.x));
    }

    void centerSelected() {
        if (const auto* object = app_.universe.selected()) app_.center = displayPoint(object->position());
        refresh();
    }

    void autoFit() {
        std::vector<Vec2> points;
        for (const auto& object : app_.universe.objects()) if (object->isVisible()) points.push_back(displayPoint(object->position()));
        if (points.empty()) return;
        Vec2 lo = points.front(), hi = points.front();
        for (const Vec2 r : points) {
            lo.x = std::min(lo.x, r.x); lo.y = std::min(lo.y, r.y);
            hi.x = std::max(hi.x, r.x); hi.y = std::max(hi.y, r.y);
        }
        app_.center = 0.5 * (lo + hi);
        const double span = std::max(hi.x - lo.x, hi.y - lo.y);
        app_.meters_per_pixel = std::max(1.0, span / 750.0 * 1.15);
        if (hub_mpp_) { QSignalBlocker block(hub_mpp_); hub_mpp_->setValue(app_.meters_per_pixel); }
    }

    int reachBodyIndexFromUniverseIndex(int universe_index) const {
        return universe_index >= 0 && universe_index < static_cast<int>(app_.universe.objects().size()) ? universe_index : -1;
    }

    void rebuildObjects() {
        if (!selected_) return;
        const Vec2 preserved_center = app_.center;
        const double preserved_scale = app_.meters_per_pixel;
        const int previous_selected = app_.universe.selectedIndex();
        const int previous_source = tracer_source_ && tracer_source_->currentIndex() >= 0 ? tracer_source_->currentData().toInt() : -1;
        const int previous_ref = tracer_ref_body_ && tracer_ref_body_->currentIndex() >= 0 ? tracer_ref_body_->currentData().toInt() : -1;
        const int previous_target = target_body_ && target_body_->currentIndex() >= 0 ? target_body_->currentData().toInt() : -1;
        const int previous_target_ref = target_ref_body_ && target_ref_body_->currentIndex() >= 0 ? target_ref_body_->currentData().toInt() : -1;
        const int previous_trail = app_.trail_reference_index;

        auto clear = [](QComboBox* combo) { if (combo) { combo->blockSignals(true); combo->clear(); } };
        clear(selected_); clear(target_body_); clear(target_ref_body_); clear(tracer_ref_body_);
        clear(tracer_source_); clear(trail_ref_body_); clear(corot_origin_); clear(corot_axis_);
        if (trail_ref_body_) trail_ref_body_->addItem("Inertial / no trail reference", -1);

        for (int i = 0; i < static_cast<int>(app_.universe.objects().size()); ++i) {
            const auto& object = *app_.universe.objects()[i];
            const QString name = QString::fromStdString(object.name());
            selected_->addItem(name, i);
            if (tracer_source_) tracer_source_->addItem(name, i);
            if (target_body_) target_body_->addItem(name, i);
            if (target_ref_body_) target_ref_body_->addItem(name, i);
            if (trail_ref_body_) trail_ref_body_->addItem(name, i);
            if (corot_origin_) corot_origin_->addItem(name, i);
            if (corot_axis_) corot_axis_->addItem(name, i);
            if (tracer_ref_body_ && object.isGravityEnabled() && object.gravitationalParameter() > 0.0)
                tracer_ref_body_->addItem(name, i);
        }

        auto unblock = [](QComboBox* combo) { if (combo) combo->blockSignals(false); };
        unblock(selected_); unblock(target_body_); unblock(target_ref_body_); unblock(tracer_ref_body_);
        unblock(tracer_source_); unblock(trail_ref_body_); unblock(corot_origin_); unblock(corot_axis_);

        if (selected_->count() > 0) {
            const int index = std::clamp(previous_selected, 0, selected_->count() - 1);
            selected_->setCurrentIndex(index);
            app_.universe.selectIndex(index);
        }
        if (tracer_source_ && tracer_source_->count() > 0) {
            int index = tracer_source_->findData(previous_source);
            if (index < 0) {
                for (int i = 0; i < static_cast<int>(app_.universe.objects().size()); ++i) {
                    const auto kind = app_.universe.objects()[i]->kind();
                    if (kind == SpaceObjectKind::SpaceCraft || kind == SpaceObjectKind::TestParticle) { index = tracer_source_->findData(i); break; }
                }
            }
            if (index < 0) index = 0;
            tracer_source_->setCurrentIndex(index);
        }
        if (target_body_ && target_body_->count() > 0) {
            int index = target_body_->findData(previous_target);
            if (index < 0) {
                index = target_body_->findText("Moon");
                if (index < 0) index = 0;
            }
            target_body_->setCurrentIndex(index);
        }
        if (target_ref_body_ && target_ref_body_->count() > 0) {
            int index = target_ref_body_->findData(previous_target_ref);
            if (index < 0) index = 0;
            target_ref_body_->setCurrentIndex(index);
        }
        if (tracer_ref_body_ && tracer_ref_body_->count() > 0) {
            int index = tracer_ref_body_->findData(previous_ref);
            if (index < 0 && tracer_source_ && tracer_source_->currentIndex() >= 0)
                index = tracer_ref_body_->findData(app_.universe.strongestGravitySourceIndexFor(tracer_source_->currentData().toInt()));
            if (index < 0) index = 0;
            tracer_ref_body_->setCurrentIndex(index);
        }
        if (trail_ref_body_) {
            int index = trail_ref_body_->findData(previous_trail);
            if (index < 0) index = 0;
            trail_ref_body_->setCurrentIndex(index);
            app_.trail_reference_index = trail_ref_body_->currentData().toInt();
        }
        if (corot_origin_ && corot_origin_->count() > 0) {
            int index = corot_origin_->findData(app_.corot_origin_index);
            if (index < 0) index = 0;
            corot_origin_->setCurrentIndex(index);
            app_.corot_origin_index = corot_origin_->currentData().toInt();
        }
        if (corot_axis_ && corot_axis_->count() > 0) {
            int index = corot_axis_->findData(app_.corot_axis_index);
            if (index < 0) index = std::min(1, corot_axis_->count() - 1);
            corot_axis_->setCurrentIndex(index);
            app_.corot_axis_index = corot_axis_->currentData().toInt();
        }
        setTargetObject();
        updateInfo();
        // Rebuilding object menus is a data/UI operation and must never move
        // or zoom the camera. Combo-box callbacks may otherwise reset the
        // co-rotating center while replay objects are added or removed.
        app_.center = preserved_center;
        app_.meters_per_pixel = preserved_scale;
        if (hub_mpp_) {
            QSignalBlocker block(hub_mpp_);
            hub_mpp_->setValue(app_.meters_per_pixel);
        }
    }

    void setTargetObject() {
        if (!target_body_ || target_body_->currentIndex() < 0 || !target_x_) return;
        const int i = target_body_->currentData().toInt();
        if (i < 0 || i >= static_cast<int>(app_.universe.objects().size())) return;
        if (target_frame_ && target_frame_->currentIndex() != 0) {
            target_x_->setValue(0); target_y_->setValue(0); target_vx_->setValue(0); target_vy_->setValue(0);
            return;
        }
        const auto& object = *app_.universe.objects()[i];
        target_x_->setValue(object.position().x); target_y_->setValue(object.position().y);
        target_vx_->setValue(object.velocity().x); target_vy_->setValue(object.velocity().y);
    }

    int sourceIndex() const {
        if (tracer_source_ && tracer_source_->currentIndex() >= 0) return tracer_source_->currentData().toInt();
        return app_.universe.selectedIndex();
    }

    ReachabilitySearchConfig2D configuration() const {
        ReachabilitySearchConfig2D c;
        c.start_time_s = app_.universe.timeS();
        c.propagation_method = app_.method;
        c.calculate_first = calculate_first_ ? calculate_first_->isChecked() : true;
        c.tracer_reference_body_index = tracer_ref_body_ && tracer_ref_body_->currentIndex() >= 0 ? reachBodyIndexFromUniverseIndex(tracer_ref_body_->currentData().toInt()) : -1;
        c.constraints.target.position_m = {target_x_->value(), target_y_->value()};
        c.constraints.target.velocity_m_s = {target_vx_->value(), target_vy_->value()};
        c.constraints.target.position_tolerance_m = position_tolerance_->value();
        c.constraints.target.velocity_tolerance_m_s = velocity_tolerance_->value();
        c.constraints.target.require_velocity = require_velocity_->isChecked();
        c.constraints.target.frame = static_cast<ReachTargetFrame2D>(target_frame_->currentIndex());
        c.constraints.target.distance_origin = target_distance_origin_
            ? static_cast<ReachTargetDistanceOrigin2D>(target_distance_origin_->currentIndex())
            : ReachTargetDistanceOrigin2D::CenterOfGravity;
        c.constraints.target.target_body_index = target_body_ && target_body_->currentIndex() >= 0 ? reachBodyIndexFromUniverseIndex(target_body_->currentData().toInt()) : -1;
        c.constraints.target.reference_body_index = target_ref_body_ && target_ref_body_->currentIndex() >= 0 ? reachBodyIndexFromUniverseIndex(target_ref_body_->currentData().toInt()) : -1;
        if (c.constraints.target.frame == ReachTargetFrame2D::Inertial) c.constraints.target.target_body_index = -1;
        c.constraints.max_time_s = max_days_->value() * DAY;
        c.constraints.max_delta_v_m_s = max_dv_->value();
        c.constraints.max_burns = max_burns_->value();
        c.spawning.initial_mode = static_cast<ReachInitialSpawnMode2D>(spawn_mode_->currentIndex());
        c.spawning.initial_tracers = initial_count_->value();
        c.spawning.selected_position_variation_m = selected_position_variation_->value();
        c.spawning.selected_velocity_variation_m_s = selected_velocity_variation_->value();
        c.spawning.full_orbit_velocity_variation_m_s = full_orbit_velocity_variation_->value();
        c.spawning.enable_children = children_on_->isChecked();
        c.spawning.children_per_spawn = children_count_->value();
        c.spawning.spawn_each_delta_v_step = each_delta_v_step_->isChecked();
        c.spawning.auto_reduce_local_burn_step = auto_local_burn_step_->isChecked();
        c.controls.mode = static_cast<ReachSearchMode2D>(search_mode_->currentIndex());
        c.controls.bias_mode = static_cast<ReachBiasMode2D>(bias_mode_->currentIndex());
        c.controls.burn_attempt_probability = burn_chance_->value();
        c.controls.min_delta_v_per_burn_m_s = minimum_delta_v_->value();
        c.controls.direction_mode = static_cast<ReachDirectionMode2D>(direction_mode_->currentIndex());
        c.controls.allow_prograde = allow_prograde_->isChecked();
        c.controls.allow_retrograde = allow_retrograde_->isChecked();
        c.controls.direction_samples = direction_samples_->value();
        c.controls.continuous_direction_samples = direction_samples_->value();
        c.controls.lock_continuous_acceleration = lock_continuous_accel_->isChecked();
        c.controls.continuous_thrust_accel_m_s2 = continuous_accel_fixed_->value();
        c.controls.continuous_accel_min_m_s2 = continuous_accel_min_->value();
        c.controls.continuous_accel_max_m_s2 = continuous_accel_max_->value();
        c.controls.continuous_accel_step_m_s2 = continuous_accel_step_->value();
        c.controls.continuous_direction_policy = static_cast<ReachContinuousDirectionPolicy2D>(continuous_direction_policy_->currentIndex());
        c.controls.event_guidance_strength = event_guidance_strength_->value();
        c.controls.heuristic_fraction = guided_direction_fraction_->value();
        c.controls.orbital_event_window_fraction = event_window_fraction_->value();
        c.controls.event_ramp_width_fraction = event_ramp_width_->value();
        c.controls.event_ramp_sharpness = event_ramp_sharpness_->value();
        c.controls.event_ramp_before_multiplier = event_ramp_before_->value();
        c.controls.event_ramp_after_multiplier = event_ramp_after_->value();
        c.controls.periapsis_probability_multiplier = periapsis_weight_->value();
        c.controls.apoapsis_probability_multiplier = apoapsis_weight_->value();
        c.controls.encounter_probability_multiplier = encounter_weight_->value();
        c.controls.target_window_probability_multiplier = target_weight_->value();
        c.controls.burn_cooldown_s = burn_cooldown_->value();
        c.controls.non_event_delta_v_reserve_fraction = non_event_reserve_->value();
        c.controls.non_event_max_burn_fraction = non_event_burn_cap_->value();
        c.controls.gravity_significance_ratio = gravity_significance_->value();
        c.controls.gravity_field_switch_ratio = gravity_switch_ratio_->value();
        c.controls.target_window_horizon_s = target_window_horizon_->value();
        c.controls.target_window_distance_multiplier = target_window_multiplier_->value();
        c.spawning.encounter_spawn_radius_multiplier = encounter_radius_multiplier_->value();
        c.pruning.enable_density_evaluation = density_eval_->isChecked();
        c.pruning.remove_duplicates = duplicate_remove_->isChecked();
        c.pruning.remove_energy_locked = energy_lock_remove_->isChecked();
        c.pruning.remove_boundary_interior = boundary_remove_->isChecked();
        c.pruning.terminate_on_impact = impact_terminate_->isChecked();
        c.pruning.terminate_on_target_hit = success_terminate_->isChecked();
        c.pruning.cell_density_threshold = density_threshold_->value();
        c.pruning.mode = c.pruning.enable_density_evaluation ? ReachPruneMode2D::DensityEvaluation : ReachPruneMode2D::None;

        ReachRegionResolution2D global;
        global.kind = ReachRegionKind2D::Global;
        global.dt_s = app_.dt;
        global.position_cell_m = cell_global_->value();
        global.velocity_cell_m_s = std::max(1.0, delta_v_step_->value() * 4.0);
        global.delta_v_step_m_s = delta_v_step_->value();
        global.burn_angle_step_deg = 360.0 / std::max(2, direction_samples_->value());
        global.refinement_radius_m = 1.0e12;
        ReachRegionResolution2D local = global;
        local.kind = ReachRegionKind2D::LocalBody;
        local.dt_s = app_.local_dt;
        local.position_cell_m = cell_local_->value();
        local.velocity_cell_m_s = std::max(1.0, delta_v_step_->value());
        local.delta_v_step_m_s = std::max(0.1, delta_v_step_->value() / 4.0);
        local.refinement_radius_m = local_influence_radius_->value();
        ReachRegionResolution2D encounter = local;
        encounter.kind = ReachRegionKind2D::Encounter;
        encounter.dt_s = std::max(0.01, app_.local_dt / 3.0);
        encounter.position_cell_m = std::max(1.0, cell_local_->value() / 4.0);
        encounter.refinement_radius_m = 2.0e7;
        c.regions = {global, local, encounter};
        return c;
    }

    void synchronizeReachBodies(const std::vector<ReachBody2D>& bodies, bool append_trails) {
        for (const auto& body : bodies) {
            auto it = std::find_if(app_.universe.objects().begin(), app_.universe.objects().end(),
                                   [&](const auto& object) { return object->name() == body.name; });
            if (it == app_.universe.objects().end()) continue;
            (*it)->setPosition(body.state.r_m);
            (*it)->setVelocity(body.state.v_m_s);
            if (append_trails && (*it)->isVisible()) (*it)->pushTrailPoint();
        }
    }

    void appendResultPaths(const std::vector<ReachPath2D>& paths,
                           const ReachabilitySearchResult2D& source,
                           const ReachabilityProblem2D& problem) {
        for (auto path : paths) {
            const std::uint64_t old_id = path.id;
            path.id = archive_next_id_++;
            if (path.parent_id == old_id) path.parent_id = 0;

            // All replay samples use absolute global epochs. Repair any route
            // produced by an older mixed elapsed/absolute timestamp path and
            // keep the sample vector strictly ordered for interpolation.
            const double expected_final_epoch = source.config.start_time_s + path.time_s;
            if (!path.samples.empty()) {
                auto& last = path.samples.back();
                if (last.time_s + EPS < path.samples.front().time_s &&
                    std::abs(last.time_s - path.time_s) < 1.0e-6 * std::max(1.0, std::abs(path.time_s))) {
                    last.time_s = expected_final_epoch;
                }
                // Preserve equal-time pre/post impulse samples. Stable sorting
                // keeps their physical order while repairing only backward time.
                std::stable_sort(path.samples.begin(), path.samples.end(),
                                 [](const ReachSample2D& a, const ReachSample2D& b) {
                                     return a.time_s < b.time_s;
                                 });
            }

            archive_start_bodies_[path.id] = source.start_bodies;
            archive_start_states_[path.id] = source.start_state;
            archive_problems_[path.id] = problem;
            archive_.push_back(std::move(path));
        }
    }

    void runSearch() {
        const int source = sourceIndex();
        if (source < 0) { log("Select a tracer source object first."); return; }
        if (direction_mode_ && direction_mode_->currentIndex() == static_cast<int>(ReachDirectionMode2D::ProgradeRetrogradeOnly) &&
            allow_prograde_ && allow_retrograde_ && !allow_prograde_->isChecked() && !allow_retrograde_->isChecked()) {
            QMessageBox::warning(this, "No firing direction enabled", "Enable prograde, retrograde, or switch to Any direction before running reachability.");
            return;
        }
        if (app_.mode == WorkspaceMode::TrajectoryViewer) leaveTrajectoryViewer();
        pre_reachability_ = captureSnapshot();
        have_pre_reachability_ = true;
        live_ = {};
        displayed_.clear();
        cancel_.store(false);
        last_config_ = configuration();
        last_problem_ = make_reachability_problem_from_universe(app_.universe, source);
        if (!last_config_.calculate_first && source >= 0 && source < static_cast<int>(app_.universe.objects().size()))
            app_.universe.objects()[source]->setVisible(false);
        running_reachability_ = true;
        updateHubForMode();
        progress_->setValue(0);
        run_status_->setText(QString("Running from global t=%1 d...").arg(last_config_.start_time_s / DAY, 0, 'f', 5));
        QApplication::setOverrideCursor(Qt::WaitCursor);
        try {
            last_result_ = run_reachability_search(last_problem_, last_config_, [this](const LiveTracerFrame2D& frame) {
                progress_->setValue(static_cast<int>(100 * frame.progress_01));
                run_status_->setText(QString::fromStdString(frame.stage) +
                    QString(" | t=%1 d | live %2 | spawned %3 | pruned %4 | terminated %5")
                        .arg(frame.time_s / DAY, 0, 'f', 5)
                        .arg(frame.live_states.size()).arg(frame.total_spawned)
                        .arg(frame.total_pruned).arg(frame.total_terminated));
                if (!last_config_.calculate_first) {
                    live_ = frame;
                    synchronizeReachBodies(frame.bodies, true);
                    app_.universe.setTimeS(frame.time_s);
                    updateGlobalTimeDisplay();
                    view_->update();
                }
                QApplication::processEvents();
            }, &cancel_);
            appendResultPaths(last_result_.successful_paths, last_result_, last_problem_);
            appendResultPaths(last_result_.near_miss_paths, last_result_, last_problem_);
            appendResultPaths(last_result_.terminated_paths, last_result_, last_problem_);
            updateTable();
            progress_->setValue(100);
            run_status_->setText(QString("Complete: %1 successes, %2 survivors, %3 terminated/pruned, %4 clusters")
                                 .arg(last_result_.successful_paths.size()).arg(last_result_.near_miss_paths.size())
                                 .arg(last_result_.terminated_paths.size()).arg(last_result_.clusters.size()));
            log(QString("Run tracers unloaded. Trajectory Archive stores %1 archived routes.").arg(archive_.size()));
        } catch (const std::exception& e) {
            QMessageBox::warning(this, "Reachability run failed", e.what());
            log(QString("Search failed: ") + e.what());
            run_status_->setText(QString("Search failed: ") + e.what());
        }
        live_ = {};
        displayed_.clear();
        if (have_pre_reachability_) restoreSnapshot(pre_reachability_);
        running_reachability_ = false;
        updateHubForMode();
        QApplication::restoreOverrideCursor();
        mode_->setCurrentIndex(static_cast<int>(WorkspaceMode::Reachability));
        view_->update();
    }

    std::vector<int> selectedRows() const {
        std::unordered_set<int> unique;
        for (auto* item : table_->selectedItems()) unique.insert(item->row());
        std::vector<int> rows(unique.begin(), unique.end());
        std::sort(rows.begin(), rows.end());
        return rows;
    }

    std::vector<ReachPath2D> selectedPaths() const {
        std::vector<ReachPath2D> out;
        for (int row : selectedRows()) {
            auto* item = table_->item(row, 0);
            if (!item) continue;
            const auto id = item->data(Qt::UserRole).toULongLong();
            auto it = std::find_if(archive_.begin(), archive_.end(), [&](const auto& path) { return path.id == id; });
            if (it != archive_.end()) out.push_back(*it);
        }
        return out;
    }

    void removeSelectedArchivePaths() {
        std::unordered_set<std::uint64_t> ids;
        for (int row : selectedRows()) {
            if (auto* item = table_->item(row, 0))
                ids.insert(item->data(Qt::UserRole).toULongLong());
        }
        if (ids.empty()) return;

        const bool removes_loaded_path = std::any_of(
            viewer_path_ids_.begin(), viewer_path_ids_.end(),
            [&](std::uint64_t id) { return ids.count(id) > 0; });
        if (removes_loaded_path) unloadViewerObjects(true);

        archive_.erase(std::remove_if(archive_.begin(), archive_.end(),
                                      [&](const ReachPath2D& path) { return ids.count(path.id) > 0; }),
                       archive_.end());
        displayed_.erase(std::remove_if(displayed_.begin(), displayed_.end(),
                                        [&](const ReachPath2D& path) { return ids.count(path.id) > 0; }),
                         displayed_.end());
        viewer_path_ids_.erase(std::remove_if(viewer_path_ids_.begin(), viewer_path_ids_.end(),
                                              [&](std::uint64_t id) { return ids.count(id) > 0; }),
                               viewer_path_ids_.end());
        for (const auto id : ids) {
            archive_start_bodies_.erase(id);
            archive_start_states_.erase(id);
            archive_problems_.erase(id);
        }
        updateTable();
        if (app_.mode == WorkspaceMode::TrajectoryViewer && !viewer_path_ids_.empty())
            reloadViewerSelection();
        view_->update();
        log(QString("Removed %1 selected trajectories from the archive.").arg(ids.size()));
    }

    void removeReplayObjects() {
        std::string preferred_selection;
        if (const auto* selected = app_.universe.selected();
            selected && selected->name().rfind("Reach tracer ", 0) != 0)
            preferred_selection = selected->name();

        for (int i = static_cast<int>(app_.universe.objects().size()) - 1; i >= 0; --i) {
            if (app_.universe.objects()[i]->name().rfind("Reach tracer ", 0) == 0) {
                app_.universe.selectIndex(i);
                app_.universe.removeSelected();
            }
        }
        if (!preferred_selection.empty()) {
            for (int i = 0; i < static_cast<int>(app_.universe.objects().size()); ++i) {
                if (app_.universe.objects()[i]->name() == preferred_selection) {
                    app_.universe.selectIndex(i);
                    break;
                }
            }
        } else {
            for (int i = 0; i < static_cast<int>(app_.universe.objects().size()); ++i) {
                const auto kind = app_.universe.objects()[i]->kind();
                if (kind == SpaceObjectKind::SpaceCraft || kind == SpaceObjectKind::TestParticle) {
                    app_.universe.selectIndex(i);
                    break;
                }
            }
        }
    }

    void unloadViewerObjects(bool preserve_selection) {
        removeReplayObjects();
        viewer_playing_ = false;
        displayed_.clear();
        if (!preserve_selection) viewer_path_ids_.clear();
        rebuildObjects();
    }

    void leaveTrajectoryViewer() {
        unloadViewerObjects(true);
        if (have_pre_viewer_) restoreSnapshot(pre_viewer_);
        have_pre_viewer_ = false;
    }

    void restorePreViewerVisibility() {
        if (!have_pre_viewer_) return;
        for (const auto& state : pre_viewer_.objects) {
            auto it = std::find_if(app_.universe.objects().begin(), app_.universe.objects().end(),
                                   [&](const auto& object) { return object->name() == state.name; });
            if (it != app_.universe.objects().end()) (*it)->setVisible(state.visible);
        }
    }

    static bool samplesMonotonic(const ReachPath2D& path) {
        for (std::size_t i = 1; i < path.samples.size(); ++i)
            if (path.samples[i].time_s + EPS < path.samples[i - 1].time_s) return false;
        return true;
    }

    void loadPathsIntoViewer(const std::vector<ReachPath2D>& requested_paths) {
        if (requested_paths.empty()) {
            log("Trajectory Viewer: no archived trajectory is selected.");
            return;
        }

        std::vector<ReachPath2D> paths = requested_paths;
        for (auto& path : paths) {
            if (path.samples.empty()) {
                log(QString("Trajectory %1 has no recorded samples and cannot be replayed.").arg(path.id));
                return;
            }
            if (!samplesMonotonic(path)) {
                std::stable_sort(path.samples.begin(), path.samples.end(),
                                 [](const ReachSample2D& a, const ReachSample2D& b) {
                                     return a.time_s < b.time_s;
                                 });
            }
        }

        const std::uint64_t base_id = paths.front().id;
        const auto body_it = archive_start_bodies_.find(base_id);
        const auto state_it = archive_start_states_.find(base_id);
        if (body_it == archive_start_bodies_.end() || state_it == archive_start_states_.end()) {
            log("Selected trajectory has no saved start snapshot.");
            QMessageBox::warning(this, "Trajectory Viewer",
                                 "The selected trajectory has no saved universe snapshot and cannot be replayed.");
            return;
        }

        const double base_start = paths.front().samples.front().time_s;
        for (const auto& path : paths) {
            const auto snapshot = archive_start_bodies_.find(path.id);
            if (snapshot == archive_start_bodies_.end() ||
                std::abs(path.samples.front().time_s - base_start) > 1.0e-6) {
                QMessageBox::warning(this, "Trajectory Viewer",
                    "Selected trajectories come from incompatible start epochs or runs. "
                    "Open trajectories from the same run together.");
                return;
            }
        }

        viewer_path_ids_.clear();
        for (const auto& path : paths) viewer_path_ids_.push_back(path.id);

        removeReplayObjects();
        restorePreViewerVisibility();
        for (const auto& body : body_it->second) {
            auto it = std::find_if(app_.universe.objects().begin(), app_.universe.objects().end(),
                                   [&](const auto& object) { return object->name() == body.name; });
            if (it != app_.universe.objects().end()) {
                (*it)->setPosition(body.state.r_m);
                (*it)->setVelocity(body.state.v_m_s);
                (*it)->clearTrail();
                (*it)->setVisible(true);
            }
        }

        // Hide the source template by name rather than by a stale object index.
        const auto problem_it = archive_problems_.find(base_id);
        if (problem_it != archive_problems_.end()) {
            const int source = problem_it->second.spacecraft_source_index;
            if (source >= 0 && source < static_cast<int>(problem_it->second.bodies.size())) {
                const std::string source_name = problem_it->second.bodies[source].name;
                auto source_object = std::find_if(app_.universe.objects().begin(), app_.universe.objects().end(),
                                                  [&](const auto& object) { return object->name() == source_name; });
                if (source_object != app_.universe.objects().end()) (*source_object)->setVisible(false);
            }
        }

        displayed_ = paths;
        int first_replay_index = -1;
        for (const auto& path : paths) {
            const int index = app_.universe.addTestParticle();
            if (first_replay_index < 0) first_replay_index = index;
            auto& object = *app_.universe.objects()[index];
            object.setName("Reach tracer " + std::to_string(path.id));
            const State2D start = path.samples.front().state;
            object.setPosition(start.r_m);
            object.setVelocity(start.v_m_s);
            const double initial_budget = std::max(1.0, path.samples.front().remaining_delta_v_m_s);
            const QColor start_color = deltaVColor(path.samples.front().remaining_delta_v_m_s / initial_budget, 255);
            object.setColor(start_color.red(), start_color.green(), start_color.blue());
            object.setDrawRadiusPx(1.5f);
            object.setCollisionEnabled(false);
            object.setGravityEnabled(false);
            object.clearTrail();
        }

        viewer_start_time_ = base_start;
        viewer_end_time_ = viewer_start_time_;
        for (const auto& path : paths)
            viewer_end_time_ = std::max(viewer_end_time_, path.samples.back().time_s);

        app_.universe.setTimeS(viewer_start_time_);
        app_.universe.paused = true;
        // Playback is observational. Physical collision resolution can mutate
        // or remove the one shared universe's bodies and invalidate replay.
        app_.universe.collisionsEnabled = false;
        viewer_playing_ = false;
        if (first_replay_index >= 0) app_.universe.selectIndex(first_replay_index);
        rebuildObjects();
        resetViewerBodyHistory();
        updateViewerFrame();

        // Preserve the user's zoom and camera whenever the route is already in
        // view. If it is completely off-screen, center once on the first tracer
        // so opening the viewer cannot appear to do nothing.
        if (first_replay_index >= 0 && view_) {
            const Vec2 tracer_display = displayPoint(app_.universe.objects()[first_replay_index]->position());
            const double visible_radius = 0.45 * std::max(view_->width(), view_->height()) * app_.meters_per_pixel;
            if (norm(tracer_display - app_.center) > std::max(1.0, visible_radius))
                app_.center = tracer_display;
        }

        updateGlobalTimeDisplay();
        view_->update();
        log(QString("Trajectory Viewer loaded %1 route(s), t=%2 to %3 days.")
                .arg(paths.size())
                .arg(viewer_start_time_ / DAY, 0, 'f', 5)
                .arg(viewer_end_time_ / DAY, 0, 'f', 5));
    }

    void reloadViewerSelection() {
        if (viewer_path_ids_.empty()) return;
        std::vector<ReachPath2D> paths;
        for (auto id : viewer_path_ids_) {
            auto it = std::find_if(archive_.begin(), archive_.end(), [&](const auto& path) { return path.id == id; });
            if (it != archive_.end()) paths.push_back(*it);
        }
        loadPathsIntoViewer(paths);
    }

    void loadSelected() {
        const auto paths = selectedPaths();
        if (paths.empty()) return;
        viewer_path_ids_.clear();
        for (const auto& path : paths) viewer_path_ids_.push_back(path.id);
        main_tabs_->setCurrentIndex(0);
        if (mode_->currentIndex() == static_cast<int>(WorkspaceMode::TrajectoryViewer)) loadPathsIntoViewer(paths);
        else mode_->setCurrentIndex(static_cast<int>(WorkspaceMode::TrajectoryViewer));
    }

    void showNearby() {
        const auto selected = selectedPaths();
        if (selected.empty()) return;
        std::vector<ReachPath2D> nearby;
        for (const auto& seed : selected) {
            auto matches = nearby_paths(seed, archive_, 8.0, 100);
            nearby.insert(nearby.end(), matches.begin(), matches.end());
        }
        viewer_path_ids_.clear();
        for (const auto& path : nearby) viewer_path_ids_.push_back(path.id);
        main_tabs_->setCurrentIndex(0);
        if (mode_->currentIndex() == static_cast<int>(WorkspaceMode::TrajectoryViewer)) loadPathsIntoViewer(nearby);
        else mode_->setCurrentIndex(static_cast<int>(WorkspaceMode::TrajectoryViewer));
        log(QString("Loaded %1 nearby archived trajectories.").arg(nearby.size()));
    }

    void refineSelected(bool pairs) {
        const auto paths = selectedPaths();
        if (paths.empty()) return;
        if (pairs && paths.size() < 2) { log("Pair refinement needs at least two trajectories."); return; }
        cancel_.store(false);
        auto config = last_config_;
        config.spawning.initial_tracers = std::max<std::size_t>(300, paths.size() * 150);
        const auto problem_it = archive_problems_.find(paths.front().id);
        const ReachabilityProblem2D& problem = problem_it == archive_problems_.end() ? last_problem_ : problem_it->second;
        QApplication::setOverrideCursor(Qt::WaitCursor);
        auto result = refine_reachability_paths(problem, config, paths, 4, [this](const LiveTracerFrame2D& frame) {
            progress_->setValue(static_cast<int>(100 * frame.progress_01));
            run_status_->setText("Refining selected families / pairs");
            QApplication::processEvents();
        }, &cancel_);
        appendResultPaths(result.successful_paths, result, problem);
        appendResultPaths(result.near_miss_paths, result, problem);
        appendResultPaths(result.terminated_paths, result, problem);
        updateTable();
        QApplication::restoreOverrideCursor();
        mode_->setCurrentIndex(static_cast<int>(WorkspaceMode::Reachability));
        view_->update();
    }

    void recordViewerBodyHistory() {
        viewer_body_history_times_.push_back(app_.universe.timeS());
        for (const auto& object : app_.universe.objects()) {
            if (object->name().rfind("Reach tracer ", 0) == 0) continue;
            viewer_body_history_[object->name()].push_back(object->position());
        }
    }

    void resetViewerBodyHistory() {
        viewer_body_history_times_.clear();
        viewer_body_history_.clear();
        recordViewerBodyHistory();
    }

    Vec2 viewerBodyPositionAt(const std::string& name, double time_s) const {
        const auto hit = viewer_body_history_.find(name);
        if (hit == viewer_body_history_.end() || hit->second.empty() || viewer_body_history_times_.empty())
            return {0.0, 0.0};
        const auto& positions = hit->second;
        if (time_s <= viewer_body_history_times_.front()) return positions.front();
        if (time_s >= viewer_body_history_times_.back()) return positions.back();
        auto hi = std::lower_bound(viewer_body_history_times_.begin(), viewer_body_history_times_.end(), time_s);
        const std::size_t upper = static_cast<std::size_t>(std::distance(viewer_body_history_times_.begin(), hi));
        const std::size_t lower = upper - 1;
        const double t0 = viewer_body_history_times_[lower];
        const double t1 = viewer_body_history_times_[upper];
        const double u = t1 > t0 ? (time_s - t0) / (t1 - t0) : 0.0;
        return positions[lower] + u * (positions[upper] - positions[lower]);
    }

    Vec2 viewerRoutePoint(const ReachPath2D&, const ReachSample2D& sample) const {
        if (app_.mode != WorkspaceMode::TrajectoryViewer || app_.trail_reference_index < 0 ||
            app_.trail_reference_index >= static_cast<int>(app_.universe.objects().size()))
            return sample.state.r_m;
        const auto& reference = app_.universe.objects()[app_.trail_reference_index];
        if (reference->name().rfind("Reach tracer ", 0) == 0) return sample.state.r_m;
        const auto history = viewer_body_history_.find(reference->name());
        if (history == viewer_body_history_.end() || history->second.empty()) return sample.state.r_m;
        const Vec2 historical_reference = viewerBodyPositionAt(reference->name(), sample.time_s);
        return sample.state.r_m - historical_reference + reference->position();
    }

    ReachSample2D sampleAt(const ReachPath2D& path, double time) const {
        if (path.samples.empty()) return {time, path.final_state, path.remaining_delta_v_m_s, false};
        if (time <= path.samples.front().time_s) return path.samples.front();
        if (time >= path.samples.back().time_s) return path.samples.back();
        auto hi = std::lower_bound(path.samples.begin(), path.samples.end(), time,
                                   [](const ReachSample2D& sample, double x) { return sample.time_s < x; });
        auto lo = hi - 1;
        const double den = hi->time_s - lo->time_s;
        const double u = den > 0 ? (time - lo->time_s) / den : 0.0;
        ReachSample2D out;
        out.time_s = time;
        out.state.r_m = lo->state.r_m + u * (hi->state.r_m - lo->state.r_m);
        out.state.v_m_s = lo->state.v_m_s + u * (hi->state.v_m_s - lo->state.v_m_s);
        out.remaining_delta_v_m_s = lo->remaining_delta_v_m_s +
            u * (hi->remaining_delta_v_m_s - lo->remaining_delta_v_m_s);
        out.thrusting = lo->thrusting || hi->thrusting;
        return out;
    }

    void updateViewerFrame() {
        const double time = app_.universe.timeS();
        for (auto id : viewer_path_ids_) {
            auto path = std::find_if(archive_.begin(), archive_.end(), [&](const auto& p) { return p.id == id; });
            if (path == archive_.end()) continue;
            auto object = std::find_if(app_.universe.objects().begin(), app_.universe.objects().end(),
                                       [&](const auto& o) { return o->name() == "Reach tracer " + std::to_string(id); });
            if (object == app_.universe.objects().end()) continue;
            const auto sample = sampleAt(*path, time);
            (*object)->setPosition(sample.state.r_m);
            (*object)->setVelocity(sample.state.v_m_s);
            const double initial_budget = path->samples.empty()
                ? std::max(1.0, path->remaining_delta_v_m_s + path->delta_v_used_m_s)
                : std::max(1.0, path->samples.front().remaining_delta_v_m_s);
            const QColor tracer_color = deltaVColor(sample.remaining_delta_v_m_s / initial_budget, 255);
            (*object)->setColor(tracer_color.red(), tracer_color.green(), tracer_color.blue());
            (*object)->clearTrail();
        }
    }

    void restartViewer() {
        if (viewer_path_ids_.empty()) return;
        const auto it = archive_start_bodies_.find(viewer_path_ids_.front());
        if (it == archive_start_bodies_.end()) return;
        for (const auto& body : it->second) {
            auto object = std::find_if(app_.universe.objects().begin(), app_.universe.objects().end(),
                                       [&](const auto& x) { return x->name() == body.name; });
            if (object != app_.universe.objects().end()) {
                (*object)->setPosition(body.state.r_m);
                (*object)->setVelocity(body.state.v_m_s);
                (*object)->clearTrail();
            }
        }
        app_.universe.setTimeS(viewer_start_time_);
        resetViewerBodyHistory();
        updateViewerFrame();
        updateGlobalTimeDisplay();
        view_->update();
    }

    void seekViewerEpoch(double target) {
        if (viewer_path_ids_.empty()) return;
        target = std::clamp(target, viewer_start_time_, viewer_end_time_);
        restartViewer();
        while (app_.universe.timeS() + EPS < target) {
            const double h = std::min(std::max(1.0, app_.dt), target - app_.universe.timeS());
            app_.universe.propagate(h, app_.method);
            recordViewerBodyHistory();
        }
        app_.universe.setTimeS(target);
        updateViewerFrame();
        updateGlobalTimeDisplay();
        view_->update();
    }

    void stepViewer(double direction) {
        if (viewer_path_ids_.empty()) return;
        seekViewerEpoch(app_.universe.timeS() + direction * std::max(1.0, app_.dt));
    }

    void updateTable() {
        if (!table_) return;
        table_->setSortingEnabled(false);
        table_->setRowCount(static_cast<int>(archive_.size()));
        for (int row = 0; row < static_cast<int>(archive_.size()); ++row) {
            const auto& path = archive_[row];
            auto setText = [&](int column, const QString& text) {
                table_->setItem(row, column, new QTableWidgetItem(text));
            };
            auto setNumber = [&](int column, const QString& text, double value) {
                table_->setItem(row, column, new NumericTableWidgetItem(text, value));
            };

            auto* id_item = new NumericTableWidgetItem(QString::number(path.id), static_cast<double>(path.id));
            id_item->setData(Qt::UserRole, QVariant::fromValue<qulonglong>(path.id));
            table_->setItem(row, 0, id_item);
            setNumber(1, path.success ? "yes" : "no", path.success ? 1.0 : 0.0);
            setNumber(2, QString::number(path.cluster_id), path.cluster_id);
            setNumber(3, QString::number(path.family_id), path.family_id);
            setText(4, QString::fromStdString(path.classification));
            setNumber(5, QString::number(path.miss_distance_m / 1000.0, 'f', 2), path.miss_distance_m / 1000.0);
            setNumber(6, QString::number(path.final_relative_speed_m_s, 'f', 2), path.final_relative_speed_m_s);
            setNumber(7, QString::number(path.delta_v_used_m_s, 'f', 2), path.delta_v_used_m_s);
            setNumber(8, QString::number(path.remaining_delta_v_m_s, 'f', 2), path.remaining_delta_v_m_s);
            setNumber(9, QString::number(path.time_s / DAY, 'f', 4), path.time_s / DAY);
            setNumber(10, QString::number(path.maneuvers.size()), static_cast<double>(path.maneuvers.size()));
            int peri = 0, apo = 0, encounter = 0, target = 0, explore = 0;
            for (const auto& maneuver : path.maneuvers) {
                const std::string& reason = maneuver.reason;
                if (reason.find("periapsis") != std::string::npos && reason.find("apoapsis") == std::string::npos) ++peri;
                else if (reason.find("apoapsis") != std::string::npos) ++apo;
                else if (reason.find("encounter") != std::string::npos) ++encounter;
                else if (reason.find("target") != std::string::npos) ++target;
                else ++explore;
            }
            const QString guidance = path.maneuvers.empty() ? "coast" :
                QString("P%1 A%2 E%3 T%4 X%5").arg(peri).arg(apo).arg(encounter).arg(target).arg(explore);
            setText(11, guidance);
            setNumber(12, QString::number(path.generation), path.generation);
            setNumber(13, QString::number(path.parent_id), static_cast<double>(path.parent_id));
            setText(14, QString::fromStdString(path.refinement_source));
        }
        table_->setSortingEnabled(true);
    }

    void updateInfo() {
        if (!info_) return;
        const auto* object = app_.universe.selected();
        if (!object) { info_->setText("No selection"); return; }
        std::ostringstream s;
        s << object->name() << "\nposition [" << object->position().x << ", " << object->position().y << "] m"
          << "\nvelocity [" << object->velocity().x << ", " << object->velocity().y << "] m/s"
          << "\nspeed " << norm(object->velocity()) << " m/s"
          << "\nmass " << object->massKg() << " kg";
        info_->setText(QString::fromStdString(s.str()));
    }

    void tick() {
        if (app_.mode == WorkspaceMode::TrajectoryViewer) {
            if (viewer_playing_ && !viewer_path_ids_.empty()) {
                double target = app_.universe.timeS() + app_.dt * app_.steps_per_frame;
                if (target > viewer_end_time_) {
                    if (viewer_loop_ && viewer_loop_->isChecked()) restartViewer();
                    else { target = viewer_end_time_; viewer_playing_ = false; }
                }
                if (viewer_playing_ || target == viewer_end_time_) seekViewerEpoch(target);
            }
        } else if (app_.mode == WorkspaceMode::Sandbox && !app_.universe.paused && !running_reachability_) {
            for (int i = 0; i < app_.steps_per_frame; ++i) app_.universe.propagate(app_.dt, app_.method);
            updateGlobalTimeDisplay();
        }
        if (app_.follow_selected && app_.universe.selected()) app_.center = displayPoint(app_.universe.selected()->position());
        updateInfo();
        view_->update();
    }

    void refresh() {
        updateInfo();
        updateGlobalTimeDisplay();
        view_->update();
    }

    void log(const QString& text) { if (log_) log_->append(text); }
};

} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    MainWindow window;
    window.show();
    return app.exec();
}
