#include <memory>
#include <queue>
#include <vector>
#include <sstream>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float32.hpp"

#include "nav2_msgs/action/navigate_to_pose.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/exceptions.h"

using std::placeholders::_1;
using std::placeholders::_2;

class ControladorMesas : public rclcpp::Node {
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    // -------------------------
    // TOLERANCIAS CONFIGURABLES
    // -------------------------
    const double TOLERANCIA_POS = 0.25;
    const double TOLERANCIA_ANG = 0.20;
    const double TIEMPO_ESTABILIDAD = 1.5;
    const double TIMEOUT_NAV = 50.0;
    const double TIMEOUT_VALIDACION = 8.0;
    const double REINICIO_MOVIMIENTO = 0.15; // 15 cm
    const double REINICIO_YAW = 0.25;

    enum State {
        IDLE,
        NAVIGATING,
        WAITING_ODOM_CONFIRM,
        ERROR
    };

    ControladorMesas() : Node("controlador_mesas")
    {
        // TF
        tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // ---------------------------
        // Publishers
        // ---------------------------
        pub_estado_ = this->create_publisher<std_msgs::msg::String>(
            "controlador_mesas/estado", 10);

        pub_cola_actual_ = this->create_publisher<std_msgs::msg::String>(
            "controlador_mesas/cola_actual", 10);

        pub_listado_colas_ = this->create_publisher<std_msgs::msg::String>(
            "controlador_mesas/listado_colas", 10);

        pub_odom_recibida_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "controlador_mesas/odom_recibida", 10);

        pub_odom_mapa_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "controlador_mesas/odom_en_mapa", 10);

        pub_distancia_objetivo_ = this->create_publisher<std_msgs::msg::Float32>(
            "controlador_mesas/distancia_objetivo", 10);

        pub_yaw_odom_ = this->create_publisher<std_msgs::msg::Float32>(
            "controlador_mesas/yaw_odom", 10);

        pub_yaw_mapa_ = this->create_publisher<std_msgs::msg::Float32>(
            "controlador_mesas/yaw_mapa", 10);

        pub_yaw_objetivo_ = this->create_publisher<std_msgs::msg::Float32>(
            "controlador_mesas/yaw_objetivo", 10);

        pub_yaw_diff_ = this->create_publisher<std_msgs::msg::Float32>(
            "controlador_mesas/yaw_diff", 10);

        pub_validacion_ = this->create_publisher<std_msgs::msg::String>(
            "controlador_mesas/validacion_estado", 10);

        pub_objetivos_descartados_ = this->create_publisher<std_msgs::msg::Float32>(
            "controlador_mesas/objetivos_descartados", 10);

        // ---------------------------
        // Suscripciones
        // ---------------------------
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 50, std::bind(&ControladorMesas::callbackOdom, this, _1));

        sub_mesas_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "entradas_mesas", 10, std::bind(&ControladorMesas::callbackEntradaMesa, this, _1));

        sub_limpiar_ = this->create_subscription<std_msgs::msg::String>(
            "controlador_mesas/limpiar_cola", 10,
            std::bind(&ControladorMesas::callbackLimpiarCola, this, _1));

        sub_timeout_ = this->create_subscription<std_msgs::msg::String>(
            "controlador_mesas/timeout_control", 10,
            std::bind(&ControladorMesas::callbackTimeoutControl, this, _1));

        // NUEVO: REINICIO SEGURO
        sub_reiniciar_ = this->create_subscription<std_msgs::msg::String>(
            "controlador_mesas/reiniciar", 10,
            std::bind(&ControladorMesas::callbackReiniciar, this, _1));

        // Nav2 client
        nav_client_ = rclcpp_action::create_client<NavigateToPose>(
            this, "navigate_to_pose");

        state_ = IDLE;

        RCLCPP_INFO(this->get_logger(), "Nodo controlador_mesas iniciado.");
    }

private:

    // ---------------- Variables internas ----------------
    State state_;
    std::queue<geometry_msgs::msg::PoseStamped> cola_;
    nav_msgs::msg::Odometry ultima_odom_;

    rclcpp::Time start_nav_time_;
    rclcpp::Time odom_stable_start_;
    rclcpp::Time inicio_validacion_odom_;

    bool odom_stable_ = false;
    bool timeout_habilitado_ = false;

    int objetivos_descartados_ = 0;

    // TF
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Publishers
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_estado_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_cola_actual_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_listado_colas_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_odom_recibida_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_odom_mapa_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_distancia_objetivo_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_yaw_odom_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_yaw_mapa_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_yaw_objetivo_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_yaw_diff_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_validacion_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_objetivos_descartados_;

    // Subs
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_mesas_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_limpiar_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_timeout_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_reiniciar_;

    // Nav2 action
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    GoalHandleNav::SharedPtr goal_handle_;

    // -------- UTILIDAD: Yaw ----------
    double yawFromQuat(const geometry_msgs::msg::Quaternion &q) {
        double siny = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy = 1.0 - 2.0 * (q.y*q.y + q.z*q.z);
        return std::atan2(siny, cosy);
    }

    // -------- Publicador interno --------
    void publicar(const std::string &msg) {
        std_msgs::msg::String m;
        m.data = msg;
        pub_estado_->publish(m);
        RCLCPP_INFO(this->get_logger(), "%s", msg.c_str());
    }

    // ============================
    //   REINICIO SEGURO
    // ============================
    void callbackReiniciar(const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == "reiniciar") reiniciarNodo();
    }

    void reiniciarNodo() {
        publicar("Reiniciando completamente el nodo...");

        // Cancelar goal de forma segura sin matar el nodo
        if (goal_handle_) {
            try {
                auto st = goal_handle_->get_status();

                if (st == rclcpp_action::GoalStatus::STATUS_ACCEPTED ||
                    st == rclcpp_action::GoalStatus::STATUS_EXECUTING)
                {
                    nav_client_->async_cancel_goal(goal_handle_);
                    publicar("Navegación cancelada por reinicio.");
                }

            } catch (const std::exception &e) {
                RCLCPP_WARN(this->get_logger(),
                    "Error al cancelar goal durante reinicio: %s", e.what());
            }
        }

        // Reset hard de todo
        while (!cola_.empty()) cola_.pop();

        odom_stable_ = false;
        timeout_habilitado_ = false;
        objetivos_descartados_ = 0;

        goal_handle_.reset();   // <<< IMPORTANTE para evitar punteros colgantes

        state_ = IDLE;
        publicar("Reinicio completado correctamente.");
        publicarCola();
    }

    // -------- Callback Timeout ON/OFF --------
    void callbackTimeoutControl(const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == "on") {
            timeout_habilitado_ = true;
            publicar("Timeout habilitado.");
        } else if (msg->data == "off") {
            timeout_habilitado_ = false;
            publicar("Timeout deshabilitado.");
        } else {
            publicar("Comando timeout inválido. Use 'on' o 'off'.");
        }
    }

    // -------- Publicar cola --------
    void publicarCola() {
        std_msgs::msg::String actual;
        std_msgs::msg::String lista;

        if (!cola_.empty()) {
            auto &m = cola_.front();
            std::stringstream ss;
            ss << "Mesa actual: (" << m.pose.position.x << ", " << m.pose.position.y << ")";
            actual.data = ss.str();
        } else {
            actual.data = "Sin mesa actual.";
        }

        pub_cola_actual_->publish(actual);

        // lista completa
        std::queue<geometry_msgs::msg::PoseStamped> copia = cola_;
        std::stringstream ss;
        ss << "Cola completa: [";
        bool first = true;

        while (!copia.empty()) {
            auto &m = copia.front();
            if (!first) ss << ", ";
            ss << "(" << m.pose.position.x << ", " << m.pose.position.y << ")";
            first = false;
            copia.pop();
        }

        ss << "]";
        lista.data = ss.str();
        pub_listado_colas_->publish(lista);
    }

    // -------- Callback Entrada Mesa --------
    void callbackEntradaMesa(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        cola_.push(*msg);
        publicar("Mesa agregada a la cola.");
        publicarCola();

        if (state_ == IDLE) iniciarNavegacion();
    }

    // -------- Callback limpiar cola --------
    void callbackLimpiarCola(const std_msgs::msg::String::SharedPtr) {
        while (!cola_.empty()) cola_.pop();
        publicar("Cola eliminada manualmente.");

        if (state_ == NAVIGATING && goal_handle_) {
            nav_client_->async_cancel_goal(goal_handle_);
            publicar("Navegación cancelada.");
        }

        state_ = IDLE;
        publicarCola();
    }

    // -------- Callback Odom --------
    void callbackOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
        ultima_odom_ = *msg;

        geometry_msgs::msg::PoseStamped odom_raw;
        odom_raw.header = msg->header;
        odom_raw.pose = msg->pose.pose;

        pub_odom_recibida_->publish(odom_raw);

        if (cola_.empty()) return;

        auto objetivo = cola_.front();

        geometry_msgs::msg::PoseStamped odom_mapa;
        try {
            tf_buffer_->transform(odom_raw, odom_mapa, objetivo.header.frame_id);
        } catch (...) { return; }

        pub_odom_mapa_->publish(odom_mapa);

        double dx = objetivo.pose.position.x - odom_mapa.pose.position.x;
        double dy = objetivo.pose.position.y - odom_mapa.pose.position.y;
        double dist = std::sqrt(dx*dx + dy*dy);

        std_msgs::msg::Float32 dist_msg;
        dist_msg.data = dist;
        pub_distancia_objetivo_->publish(dist_msg);

        // yaw
        double yaw_odom = yawFromQuat(odom_raw.pose.orientation);
        double yaw_robot = yawFromQuat(odom_mapa.pose.orientation);
        double yaw_goal = yawFromQuat(objetivo.pose.orientation);

        double raw_diff = yaw_robot - yaw_goal;
        double dyaw = std::atan2(std::sin(raw_diff), std::cos(raw_diff));

        std_msgs::msg::Float32 yaw_m;
        yaw_m.data = yaw_odom; pub_yaw_odom_->publish(yaw_m);
        yaw_m.data = yaw_robot; pub_yaw_mapa_->publish(yaw_m);
        yaw_m.data = yaw_goal; pub_yaw_objetivo_->publish(yaw_m);
        yaw_m.data = dyaw;     pub_yaw_diff_->publish(yaw_m);

        // --------------------------
        // VALIDACIÓN
        // --------------------------
        if (state_ != WAITING_ODOM_CONFIRM) return;

        double tiempo_validando = (this->now() - inicio_validacion_odom_).seconds();

        if (tiempo_validando > TIMEOUT_VALIDACION) {
            publicar("Validación falló — timeout.");

            std_msgs::msg::String vs; vs.data = "validacion_timeout";
            pub_validacion_->publish(vs);

            objetivos_descartados_++;
            std_msgs::msg::Float32 n; n.data = objetivos_descartados_;
            pub_objetivos_descartados_->publish(n);

            cola_.pop();
            publicarCola();

            state_ = IDLE;
            if (!cola_.empty()) iniciarNavegacion();
            return;
        }

        if (dist > REINICIO_MOVIMIENTO || std::fabs(dyaw) > REINICIO_YAW) {
            odom_stable_ = false;
            odom_stable_start_ = this->now();
        }

        bool pos_ok = dist < TOLERANCIA_POS;
        bool ang_ok = std::fabs(dyaw) < TOLERANCIA_ANG;

        if (!pos_ok || !ang_ok) {
            std_msgs::msg::String vs;

            if (!pos_ok) vs.data = "validacion_fallo_posicion";
            else         vs.data = "validacion_fallo_orientacion";

            pub_validacion_->publish(vs);

            odom_stable_ = false;
            return;
        }

        if (!odom_stable_) {
            odom_stable_ = true;
            odom_stable_start_ = this->now();
        }

        if ((this->now() - odom_stable_start_).seconds() >= TIEMPO_ESTABILIDAD) {
            publicar("Llegada confirmada por odometría.");

            std_msgs::msg::String vs; vs.data = "validacion_ok";
            pub_validacion_->publish(vs);

            cola_.pop();
            publicarCola();

            state_ = IDLE;
            if (!cola_.empty()) iniciarNavegacion();
        }
    }

    // -------- Iniciar navegación --------
    void iniciarNavegacion() {
        if (cola_.empty()) return;

        if (!nav_client_->wait_for_action_server(std::chrono::seconds(2))) {
            publicar("ERROR: Nav2 no disponible.");
            state_ = ERROR;
            return;
        }

        auto objetivo = cola_.front();

        NavigateToPose::Goal goal;
        goal.pose = objetivo;

        publicar("Iniciando navegación hacia mesa.");
        state_ = NAVIGATING;
        start_nav_time_ = this->now();

        auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        options.feedback_callback =
            std::bind(&ControladorMesas::feedbackCallback, this, _1, _2);
        options.result_callback =
            std::bind(&ControladorMesas::resultCallback, this, _1);

        nav_client_->async_send_goal(goal, options);

        publicarCola();
    }

    // -------- Feedback --------
    void feedbackCallback(GoalHandleNav::SharedPtr handle,
                          const std::shared_ptr<const NavigateToPose::Feedback>)
    {
        goal_handle_ = handle;
        publicar("Navegación en progreso...");
    }

    // -------- Resultado --------
    void resultCallback(const GoalHandleNav::WrappedResult &result) {
        double duracion = (this->now() - start_nav_time_).seconds();

        if (timeout_habilitado_) {
            if (duracion > TIMEOUT_NAV &&
                result.code == rclcpp_action::ResultCode::SUCCEEDED)
            {
                publicar("Timeout excedido.");
                state_ = ERROR;
                publicar("Esperando intervención humana.");
                publicarCola();
                return;
            }
        }

        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                publicar("Nav2 éxito — validando con odometría...");
                state_ = WAITING_ODOM_CONFIRM;
                odom_stable_ = false;
                inicio_validacion_odom_ = this->now();
                break;

            case rclcpp_action::ResultCode::ABORTED:
                publicar("Nav2 falló.");
                state_ = ERROR;
                break;

            case rclcpp_action::ResultCode::CANCELED:
                publicar("Nav2 cancelado.");
                state_ = ERROR;
                break;

            default:
                publicar("Error desconocido en navegación.");
                state_ = ERROR;
                break;
        }

        if (state_ == ERROR)
            publicar("Esperando intervención humana.");

        publicarCola();
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto nodo = std::make_shared<ControladorMesas>();
    rclcpp::spin(nodo);
    rclcpp::shutdown();
    return 0;
}
