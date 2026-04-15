#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <string>
#include <sstream>
#include <vector>
#include <cmath> // Necesario para M_PI

class ArduinoSerialReader : public rclcpp::Node {
public:
    ArduinoSerialReader() : Node("arduino_serial_reader"), serial_port_(-1), first_read_(true) {
        
        // =====================================================================
        // PARÁMETROS DEL ROBOT (Modifica estos valores según tu hardware)
        // =====================================================================
        ppr_ = 341.2;              // Pulsos Por Revolución (vuelta completa)
        wheel_radius_ = 0.033;     // Radio de la rueda EN METROS (ej. 33mm = 0.033m)
        // =====================================================================

        // Inicializar el publicador
        publisher_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("wheel_velocities2", 10);

        // Configuración del puerto serial
        std::string port_name = "/dev/serial0"; 
        
        serial_port_ = open(port_name.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);

        if (serial_port_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Error al abrir el puerto serial: %s. Revisa permisos (grupo dialout).", port_name.c_str());
            return;
        }

        struct termios tty;
        if (tcgetattr(serial_port_, &tty) != 0) {
            RCLCPP_ERROR(this->get_logger(), "Error obteniendo atributos del puerto serial.");
            return;
        }

        // Configurar baudrate a 115200 (Coincide con el Arduino)
        cfsetispeed(&tty, B115200);
        cfsetospeed(&tty, B115200);

        // Configuración estándar: 8N1
        tty.c_cflag &= ~PARENB;
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;
        tty.c_cflag |= CREAD | CLOCAL; 
        
        // Modo crudo (raw mode)
        tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG); 
        tty.c_iflag &= ~(IXON | IXOFF | IXANY); 
        tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL); 
        tty.c_oflag &= ~OPOST; 
        
        if (tcsetattr(serial_port_, TCSANOW, &tty) != 0) {
            RCLCPP_ERROR(this->get_logger(), "Error aplicando configuración al puerto serial.");
            return;
        }

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&ArduinoSerialReader::read_serial_data, this)
        );

        RCLCPP_INFO(this->get_logger(), "Nodo iniciado. Escuchando contadores en %s a 115200 baudios. Publicando vel (m/s) en '/wheel_velocities2'", port_name.c_str());
    }

    ~ArduinoSerialReader() {
        if (serial_port_ >= 0) {
            close(serial_port_);
        }
    }

private:
    int serial_port_;
    std::string buffer_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr publisher_;

    // Variables de configuración mecánica
    double ppr_; 
    double wheel_radius_;

    // Variables de estado para calcular la velocidad
    bool first_read_;
    rclcpp::Time prev_time_;
    std::vector<long long> prev_counts_ = {0, 0, 0, 0};

    void read_serial_data() {
        if (serial_port_ < 0) return;

        char read_buf[256];
        int bytes_read = read(serial_port_, &read_buf, sizeof(read_buf));

        if (bytes_read > 0) {
            buffer_.append(read_buf, bytes_read);
            
            size_t pos = 0;
            while ((pos = buffer_.find('\n')) != std::string::npos) {
                std::string line = buffer_.substr(0, pos);
                
                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }

                buffer_.erase(0, pos + 1);
                
                if (!line.empty()) {
                    process_and_publish(line);
                }
            }
        }
    }

    void process_and_publish(const std::string& line) {
        std::vector<long long> current_counts;
        std::stringstream ss(line);
        std::string token;

        while (std::getline(ss, token, ',')) {
            try {
                current_counts.push_back(std::stoll(token));
            } catch (const std::invalid_argument& e) {
                RCLCPP_WARN(this->get_logger(), "Dato basura recibido: no se pudo convertir a int '%s'", token.c_str());
                return; 
            } catch (const std::out_of_range& e) {
                RCLCPP_WARN(this->get_logger(), "Dato fuera de rango: '%s'", token.c_str());
                return;
            }
        }

        if (current_counts.size() == 4) {
            rclcpp::Time current_time = this->now();

            if (first_read_) {
                prev_counts_ = current_counts;
                prev_time_ = current_time;
                first_read_ = false;
                return; 
            }

            double delta_time_sec = (current_time - prev_time_).seconds();

            if (delta_time_sec <= 0.0) return;

            std::vector<float> velocities(4, 0.0);

            // Calcular la velocidad para cada motor en m/s
            for (size_t i = 0; i < 4; ++i) {
                long long delta_pulsos = current_counts[i] - prev_counts_[i];
                
                // 1. (delta_pulsos / ppr_) = Vueltas
                // 2. Vueltas * 2 * PI = Radianes
                // 3. Radianes * wheel_radius_ = Distancia en metros
                // 4. Distancia / delta_time_sec = Velocidad en m/s
                double vel_m_s = (static_cast<double>(delta_pulsos) / ppr_) * 2.0 * M_PI * wheel_radius_ / delta_time_sec;
                
                velocities[i] = static_cast<float>(vel_m_s);
                
                prev_counts_[i] = current_counts[i];
            }

            prev_time_ = current_time;

            auto msg = std_msgs::msg::Float32MultiArray();
            msg.data = velocities;
            publisher_->publish(msg);

            // Debug actualizado a m/s
            RCLCPP_INFO(this->get_logger(), "Vel (m/s) -> [FL: %.3f, FR: %.3f, BL: %.3f, BR: %.3f]", 
                        velocities[0], velocities[1], velocities[2], velocities[3]);
        } else {
             RCLCPP_WARN(this->get_logger(), "Trama incompleta. Se esperaban 4 valores, se recibieron %zu. Línea: '%s'", current_counts.size(), line.c_str());
        }
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArduinoSerialReader>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
