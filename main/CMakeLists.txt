idf_component_register(SRCS "main.cpp"
                    INCLUDE_DIRS "."
                    REQUIRES driver ultrasonic Servo MPU6050 I2Cdev
                             servo2.0
                             pca9685)