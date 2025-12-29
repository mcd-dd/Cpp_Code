#ifndef ETHERNET_H
#define ETHERNET_H
#include <iostream>
#include <string>
#include <stdio.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <netdb.h>
#include <sys/uio.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <fcntl.h>
#include <fstream>
using namespace std;

#include <memory>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include "message_queue.h"
#include <chrono>
#include <thread>
#include "global.h"
#include <errno.h> // Error integer and strerror() function
// Class which provides functionality to send and recieve data serially
class Ethernet
{
  public:

    // Constructor and Destructor
    Ethernet();
    Ethernet(std::string portName,uint16_t port);

    ~Ethernet();

    int connectSocket();

    void disconnectSocket();

    void sendMsg(std::string msg);

    int recieveMsg(std::string& msg);

    int sendAll(int sockfd, const char* data, int size);

    private:

    int clientSd;

    sockaddr_in sendSockAddr;

    char msg[1500]; 
};

#endif