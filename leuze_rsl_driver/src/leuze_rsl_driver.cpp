// Copyright 2019 Fraunhofer Institute for Manufacturing Engineering and Automation (IPA)
// Copyright 2019 Leuze electronic GmbH + Co. KG
// Licensed under the Apache License, Version 2.0

#include <ros/ros.h>
#include <string>

#if defined(RSL200)
  #include "leuze_rsl_driver/rsl200_interface.hpp"
#elif defined(RSL400)
  #include "leuze_rsl_driver/rsl400_interface.hpp"
#endif

int main(int argc, char *argv[])
{
#if defined(RSL200)
    ros::init(argc, argv, "leuze_driver_rsl200");
#elif defined(RSL400)
    ros::init(argc, argv, "leuze_driver_rsl200");
#endif
    ros::NodeHandle n;
    if (argc < 4)
    {
        std::cerr << "Not enough arguments!" << std::endl;
    }
    std::string address = argv[1];
    std::string port = argv[2];
    std::string topic = argv[3];
    std::string bind_ip = argc > 4 ? argv[4] : "0.0.0.0";
    std::string scanner_port = argc > 5 ? argv[5] : "0";

    std::cout << "address: " << address << std::endl;
    std::cout << "port: " << port << std::endl;
    std::cout << "topic: " << topic << std::endl;
    std::cout << "bind_ip: " << bind_ip << std::endl;
    std::cout << "scanner_port: " << scanner_port << std::endl;

#if defined(RSL200)
    RSL200Interface rsl_interface(address, port, topic, &n, bind_ip, scanner_port);
#elif defined(RSL400)
    RSL400Interface rsl_interface(address, port, topic, &n, bind_ip, scanner_port);
#endif
    rsl_interface.connect();

    ros::spin();
    return 0;
}
