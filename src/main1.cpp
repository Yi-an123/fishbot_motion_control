// 超声波检测距离小于10cm时自动停车

#include <Arduino.h>
#include <Esp32PcntEncoder.h>
#include <Esp32McpwmMotor.h>
#include <PidController.h>
#include <Kinematics.h>

//引入Microros和wifi相关的库
#include <WiFi.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h> // 消息接口
#include <nav_msgs/msg/odometry.h> // 里程计消息接口
#include <micro_ros_utilities/string_utilities.h> // 引入字符串内存分配初始化工具

/*================= IMU+OLED 新增头文件 =================*/
#include <Wire.h>
#include <MPU6050_light.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <sensor_msgs/msg/imu.h>
/*========================================================*/

//声明一些相关的结构体对象
rcl_allocator_t allocator; //内存分配器，用于动态内存分配管理
rclc_support_t support; // 用于存储时钟，内存分配器和上下文，用于提供支持
rclc_executor_t executor; // 执行器，用于管理订阅和计时器回调的执行
rcl_node_t node; // 节点，用于创建节点
rcl_subscription_t sub_cmd_vel; // 创建一个订阅者
geometry_msgs__msg__Twist msg_cmd_vel; // 创建一个消息对象，订阅到的数据存储到这里

rcl_publisher_t pub_odom; // 创建一个里程计发布者
nav_msgs__msg__Odometry msg_odom; // 创建一个里程计消息对象，用于存储里程计消息
rcl_timer_t timer; // 创建一个定时器，可以定时调用某个函数

/*================= IMU+OLED 新增发布者/定时器 =================*/
rcl_publisher_t pub_imu;                   // IMU 数据发布者
sensor_msgs__msg__Imu msg_imu;             // IMU 消息对象
rcl_timer_t timer_imu;                     // IMU 发布定时器
MPU6050 mpu(Wire);                         // MPU6050 传感器对象
Adafruit_SSD1306 display(128, 64, &Wire, -1); // OLED 屏对象
unsigned long last_display_update = 0;     // 显示屏刷新计时
/*================================================================*/

Esp32PcntEncoder encoders[2]; // 创建一个数组用于存储两个编码器
Esp32McpwmMotor motor;        // 创建一个名为motor的对象，用于控制电机
PidController pid_controller[2]; // 两个轮子都需要pid控制，所以创建一个数组
Kinematics kinematics;

float target_linear_speed = 20.0; //单位 毫米每秒
float target_angule_speed = 0.1; //单位 弧度每秒
float out_left_speed = 0.0; //输出的左右轮速度，不是反馈的左右轮速度
float out_right_speed = 0.0;

/*================= 超声波新增 =================*/
#define TRIG 27
#define ECHO 21
unsigned long last_ultrasound = 0; // 超声波测量计时

// 读取前方障碍物距离，单位cm
float get_distance()
{
    digitalWrite(TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG, LOW);
    double delta_time = pulseIn(ECHO, HIGH, 30000); // 超时30ms，避免长时间阻塞控制循环
    if (delta_time == 0) return 999.0; // 无回波，视为前方无障碍
    return delta_time * 0.0343 / 2; // 声速0.0343 cm/us，往返距离除以2
}
/*================================================*/

void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
    // 完成里程计的发布
    odom_t odom = kinematics.get_odom(); // 获取当前里程计
    int64_t stamp = rmw_uros_epoch_millis(); // 获取当前时间戳
    msg_odom.header.stamp.sec = static_cast<int32_t>(stamp / 1000); // 将时间戳(ms)转换为秒
    msg_odom.header.stamp.nanosec = static_cast<int32_t>(stamp % 1000) * 1e6; // 将时间戳(ms)转换为纳秒,1e6表示10的6次方
    msg_odom.pose.pose.position.x = odom.x; // 设置里程计的x坐标
    msg_odom.pose.pose.position.y = odom.y; // 设置里程计的y坐标
    msg_odom.pose.pose.position.z = 0.0; // 设置里程计的z坐标
    msg_odom.pose.pose.orientation.w = cos(odom.angle*0.5); // 设置里程计的x方向姿态
    msg_odom.pose.pose.orientation.x = 0.0; // 设置里程计的y方向姿态
    msg_odom.pose.pose.orientation.y = 0.0; // 设置里程计的z方向姿态
    msg_odom.pose.pose.orientation.z = sin(odom.angle*0.5); // 设置里程计的w方向姿态
    msg_odom.twist.twist.linear.x = odom.linear_speed; // 设置里程计的线速度
    msg_odom.twist.twist.angular.z = odom.angular_speed; // 设置里程计的角速度
    // 发布里程计，把数据发出去
    if(rcl_publish(&pub_odom, &msg_odom, NULL) != RCL_RET_OK) // != RCL_RET_OK，表示return不ok，就说明发布出错了，就打印错误信息
    {
        Serial.println("error: odom pub failed!");
    }
}

/*================= IMU+OLED 新增：IMU 发布回调 =================*/
void timer_imu_callback(rcl_timer_t * timer, int64_t last_call_time)
{
    mpu.update();  // 从 MPU6050 读取最新数据
    int64_t stamp = rmw_uros_epoch_millis();
    msg_imu.header.stamp.sec = static_cast<int32_t>(stamp / 1000);
    msg_imu.header.stamp.nanosec = static_cast<int32_t>(stamp % 1000) * 1e6;

    // 欧拉角（度）→ 四元数
    float roll  = radians(mpu.getAngleX());
    float pitch = radians(mpu.getAngleY());
    float yaw   = radians(mpu.getAngleZ());
    float cr = cos(roll * 0.5), sr = sin(roll * 0.5);
    float cp = cos(pitch * 0.5), sp = sin(pitch * 0.5);
    float cy = cos(yaw * 0.5),   sy = sin(yaw * 0.5);
    msg_imu.orientation.w = cr * cp * cy + sr * sp * sy;
    msg_imu.orientation.x = sr * cp * cy - cr * sp * sy;
    msg_imu.orientation.y = cr * sp * cy + sr * cp * sy;
    msg_imu.orientation.z = cr * cp * sy - sr * sp * cy;

    // 角速度：度/秒 → 弧度/秒
    msg_imu.angular_velocity.x = radians(mpu.getGyroX());
    msg_imu.angular_velocity.y = radians(mpu.getGyroY());
    msg_imu.angular_velocity.z = radians(mpu.getGyroZ());

    // 加速度：g → m/s²
    msg_imu.linear_acceleration.x = mpu.getAccX() * 9.81;
    msg_imu.linear_acceleration.y = mpu.getAccY() * 9.81;
    msg_imu.linear_acceleration.z = mpu.getAccZ() * 9.81;

    if(rcl_publish(&pub_imu, &msg_imu, NULL) != RCL_RET_OK)
    {
        Serial.println("error: imu pub failed!");
    }
}

/*================= IMU+OLED 新增：OLED 显示刷新 =================*/
void update_display()
{
    if (millis() - last_display_update < 1000) return;  // 1秒刷新一次
    last_display_update = millis();

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.print("WIFI_ID:"); display.println(WiFi.SSID());
    display.print("WIFI_PASSWORD:"); display.println("Qjwj6688");
    display.print("UPSERVICE_IP:"); display.println("192.168.1.102");
    display.print("FISHROS_IP:"); display.println(WiFi.localIP());
    display.display();
}
/*================================================================*/

void twist_callback(const void* msg_in)   // viod* 表示可以指向任意类型的指针
{
    // 将订阅到的消息指针转换为geometry_msgs__msg__Twist类型的指针
    const geometry_msgs__msg__Twist* msg = (const geometry_msgs__msg__Twist*)msg_in;
    target_linear_speed = msg->linear.x * 1000; // 上位机发送的消息是米每秒，需要转换为毫米每秒
    target_angule_speed = msg->angular.z; // 上位机发送的消息是弧度每秒，不需要转换
    // 运动学逆解移到loop()统一处理（包含超声波避障判断）
}

// 单独创建一个任务运行 micro-ROS 相当于一个线程
void microros_task(void* args)
{
    // 1、设置传输协议并延迟一段时间等待设置的完成
    IPAddress agent_ip;
    agent_ip.fromString("192.168.1.102"); // 设置agent的IP地址
    set_microros_wifi_transports("QJWM","Qjwj6688",agent_ip, 8888); // 设置传输协议
    delay(1000); // 等待2秒，等待WIFI连接
    // 2、初始化内存分配器
    allocator = rcl_get_default_allocator(); // 获取默认的内存分配器
    // 3、初始化支持
    rclc_support_init(&support, 0, NULL, &allocator); // 初始化支持，设置最大订阅数和最大计时器数
        //参数：&support, 最大订阅数（argc参数数量）, 最大计时器数（参数数组，没有就NULL）, allocator指针给他去分配内存
    // 4、初始化节点
    rclc_node_init_default(&node, "fishbot_node", "", &support); // 初始化节点，设置节点名称和命名空间（“”为空）
    // 5、初始化执行器
    // unsigned int num_handles = 2; // 订阅和计时器的数量，也就是设置回调函数的数量，注意这是一个要改的参数
    unsigned int num_handles = 3; // IMU 新增：改为 3（+timer_imu）
    rclc_executor_init(&executor, &support.context, num_handles, &allocator); // 初始化执行器，support.context为support的上下文
    //初始化订阅者，并将其添加到执行器中
    rclc_subscription_init_best_effort(&sub_cmd_vel, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"); 
        // 初始化订阅者，设置订阅者指针，node的指针，消息接口，话题名字
     // 添加订阅者到执行器中
    rclc_executor_add_subscription(&executor, &sub_cmd_vel, &msg_cmd_vel, &twist_callback, ON_NEW_DATA);
        //执行器指针，订阅者指针，消息指针，回调函数，回调函数的触发条件
    // 初始化 msg
    msg_odom.header.frame_id = micro_ros_string_utilities_set(msg_odom.header.frame_id, "odom");
    msg_odom.child_frame_id = micro_ros_string_utilities_set(msg_odom.child_frame_id, "base_footprint");
    // 初始化发布者和定时器
    rclc_publisher_init_best_effort(&pub_odom, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom");
        //发布者指针，界定啊指针，消息接口，话题名字
    rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(50), timer_callback);
        // 初始化定时器，设置定时器指针，support的指针，超时时间（把ms转ns），定时器回调函数
    rclc_executor_add_timer(&executor, &timer); // 将定时器添加到执行器中,参数为执行器指针和定时器指针

    /*============= IMU+OLED 新增：IMU 发布者 + 定时器 =============*/
    msg_imu.header.frame_id = micro_ros_string_utilities_set(msg_imu.header.frame_id, "imu_link");
    rclc_publisher_init_best_effort(&pub_imu, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu");
    rclc_timer_init_default(&timer_imu, &support, RCL_MS_TO_NS(50), timer_imu_callback);
    rclc_executor_add_timer(&executor, &timer_imu);
    /*================================================================*/
    // 时间同步
    while(!rmw_uros_epoch_synchronized()) // 如果时间没有同步，那就一直同步
    {
        // 先尝试同步1000ms，如果没有同步就退出然后delay10ms，再尝试同步，直到同步成功
        rmw_uros_sync_session(1000); // 同步时间
        delay(10); // 等待100ms
    }
    // 循环执行器
    rclc_executor_spin(&executor); // 循环执行器，执行订阅和计时器回调函数

}


void setup()
{
    // 初始化串口
    Serial.begin(115200); // 初始化串口通信，设置通信速率为115200
    /*================= 超声波新增：初始化引脚 =================*/
    pinMode(TRIG, OUTPUT); // 触发引脚输出模式
    pinMode(ECHO, INPUT);  // 回波引脚输入模式
    /*=========================================================*/
    /*================= IMU+OLED 新增：I2C 总线初始化 =================*/
    Wire.begin(18, 19);  // SDA=18, SCL=19，MPU6050 和 OLED 共用
    /*==============================================================*/
    /*================= IMU+OLED 新增：OLED 屏初始化 =================*/
    if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C))
    {
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 0);
        display.println("FishBot Starting");
        display.display();
    }
    else { Serial.println("SSD1306 init fail"); }
    /*==============================================================*/
    /*================= IMU+OLED 新增：MPU6050 初始化 =================*/
    byte mpu_status = mpu.begin();
    Serial.print("MPU6050 status: "); Serial.println(mpu_status);
    if (mpu_status == 0)
    {
        delay(1000);
        mpu.calcOffsets(true, true);  // 自动计算陀螺仪+加速度计零偏
        Serial.println("IMU ready");
    }
    /*==============================================================*/
    // 初始化电机驱动器
    motor.attachMotor(0, 22, 23); // 将电机0连接到引脚22和引脚23
    motor.attachMotor(1, 12, 13); // 将电机1连接到引脚12和引脚13
    // 初始化编码器
    encoders[0].init(0, 32, 33); // 初始化第一个编码器，使用GPIO 32和33连接
    encoders[1].init(1, 26, 25); // 初始化第二个编码器，使用GPIO 26和25连接
    // 初始化PID控制器的参数
    pid_controller[0].update_pid(0.625,0.125,0.0);
    pid_controller[1].update_pid(0.625,0.125,0.0);
    pid_controller[0].out_limit(-100,100);
    pid_controller[1].out_limit(-100,100);
    // 初始化运动学参数
    kinematics.set_wheel_distance(175); // fishbot的轮距是175mm
    kinematics.set_motor_param(0, 0.105805);
    kinematics.set_motor_param(1, 0.105805);
    
   
    // 创建一个任务运行 micro-ROS
    xTaskCreate(microros_task, "microros_task", 10240, NULL, 1, NULL);
    // 参数：函数名字，任务名字，给任务分配的内存，参数，优先级，任务句柄
}

void loop()
{
    delay(10); // 等待10毫秒
    // 读取超声波距离，每50ms测一次，避免pulseIn阻塞影响控制频率
    float distance = 999.0;
    if (millis() - last_ultrasound >= 50)
    {
        last_ultrasound = millis();
        distance = get_distance();
        Serial.printf("distance=%.1f cm\n", distance);
    }
    // 前方障碍物距离小于10cm时停车，否则按上位机指令解算左右轮目标速度
    if (distance < 10.0)
    {
        out_left_speed = 0.0;
        out_right_speed = 0.0;
    }
    else
    {
        kinematics.kinematics_inverse(target_linear_speed,target_angule_speed,&out_left_speed,&out_right_speed);
    }
    pid_controller[0].update_target(out_left_speed);
    pid_controller[1].update_target(out_right_speed);
    // 调用PID，获取动态的输出值
    kinematics.update_motor_speed(millis(), encoders[0].getTicks(), encoders[1].getTicks());
    motor.updateMotorSpeed(0,pid_controller[0].update(kinematics.get_motor_speed(0)));
    motor.updateMotorSpeed(1,pid_controller[1].update(kinematics.get_motor_speed(1)));
    // 读取并打印两个电机的速度
    //Serial.printf("speed1=%f,speed2=%f\n", current_speed[0], current_speed[1]);
    Serial.printf("x,y,yaw=%f,%f,%f\n",kinematics.get_odom().x,kinematics.get_odom().y,
        kinematics.get_odom().angle);
    /*================= IMU+OLED 新增：刷新显示屏 =================*/
    update_display();
    /*=============================================================*/
}
