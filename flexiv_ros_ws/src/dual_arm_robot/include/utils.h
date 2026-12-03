#pragma once
#include <deque>
#include <numeric>
#include <vector>
#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

class Position: public Eigen::Vector3d {
public:
    Position() : Eigen::Vector3d() {}
    Position(const Eigen::Vector3d& vec) : Eigen::Vector3d(vec) {}
    Position(double x, double y, double z) : Eigen::Vector3d(x, y, z) {}
    Position(double x) : Eigen::Vector3d(x, x, x) {}
    Position(const geometry_msgs::Pose& pose) : 
        Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z) {}
    double dis(){   //给该函数换个名字
        return norm();
    }

    Position& operator=(const Eigen::Vector3d& other) {
        this->x() = other.x();
        this->y() = other.y();
        this->z() = other.z();
        return *this;
    }
    
    geometry_msgs::Vector3 to_geometry_msgs() const {
        geometry_msgs::Vector3 msg;
        msg.x = x();
        msg.y = y();
        msg.z = z();
        return msg;
    }

    Position operator*(double scalar) const {
        return Position(x() * scalar, y() * scalar, z() * scalar);
    }
    Position operator/(double scalar) const {
        return Position(x() / scalar, y() / scalar, z() / scalar);
    }

    friend Position operator*(double scalar, const Position& pos) {
        return Position(scalar * pos.x(), scalar * pos.y(), scalar * pos.z());
    }

    Position operator*(const Position& pos) const {
        return Position(x() * pos.x(), y() * pos.y(), z() * pos.z());
    }
    Position operator/(const Position& pos) const {
        return Position(x() / pos.x(), y() / pos.y(), z() / pos.z());
    }
    Position operator+(const Position& pos) const {
        return Position(x() + pos.x(), y() + pos.y(), z() + pos.z());
    }
    Position operator-(const Position& pos) const {
        return Position(x() - pos.x(), y() - pos.y(), z() - pos.z());
    }
    Position& operator+=(const Position& pos) {
        *this = *this + pos;
        return *this;
    }

    // Position operator*(const Position& pos) const {
    //     return Position(this->cwiseProduct(pos));
    // }
    // Position operator/(const Position& pos) const {
    //     return Position(this->cwiseQuotient(pos));
    // }


    bool operator<(const Position& pos) const {
        return x() < pos.x() && y() < pos.y() && z() < pos.z();
    }

    
};

template<typename T>
class MovingAverageFilter {
private:
    std::deque<T> buffer;
    size_t buffer_size;
    T precision;


public:
    T average, variance;
    MovingAverageFilter(size_t size, T precision) : 
        buffer_size(size),
        average(),
        precision(precision) {}

    bool update(T new_value) {
        buffer.push_back(new_value);

        if(buffer.size() == buffer_size) {
            average = std::accumulate(buffer.begin(), buffer.end(), T(0)) / static_cast<T>(buffer.size());
            T sum_of_squares = std::accumulate(buffer.begin(), buffer.end(), T(0), [this](T acc, T i) {
                return acc + (i - average) * (i - average);
            });
            variance = sum_of_squares / static_cast<T>(buffer.size());
        }

        if (buffer.size() > buffer_size) {
            T xin, xi;
            xin = new_value;
            xi = buffer.front();
            buffer.pop_front();
            //滑动平均的方差计算公式
            variance += (xin - xi) / (buffer_size * buffer_size) * 
                ((xin + xi)*(buffer_size - 1) - 2.0 * buffer_size * average + 2.0 * xi);
            average += (xin - xi) / buffer_size;
        }

        return true;
    }

    bool ready() {
        return buffer.size() == buffer_size && variance < precision;
    }

};
