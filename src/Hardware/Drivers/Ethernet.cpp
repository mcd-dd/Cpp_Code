#include "../../include/Hardware/Drivers/Ethernet.h"

Ethernet::Ethernet(){}

Ethernet::Ethernet(std::string serverIp, uint16_t port)
{
    struct hostent* host = gethostbyname(serverIp.c_str()); 
    bzero((char*)&sendSockAddr, sizeof(sendSockAddr)); 
    sendSockAddr.sin_family = AF_INET; 
    sendSockAddr.sin_addr.s_addr = 
        inet_addr(inet_ntoa(*(struct in_addr*)*host->h_addr_list));
    sendSockAddr.sin_port = htons(port);
    clientSd = socket(AF_INET, SOCK_STREAM, 0);
}

Ethernet::~Ethernet(){};

int Ethernet::connectSocket()
{
    int status = connect(clientSd,
                         (sockaddr*) &sendSockAddr, sizeof(sendSockAddr));
    if(status < 0)
    {
        cout<<"Error connecting to socket!"<<endl;
        return -1;
    }
    cout << "Connected to the server!" << endl;
    return 1;
}

void Ethernet::disconnectSocket()
{
    close(clientSd);
}

void Ethernet::sendMsg(std::string message)
{
    memset(&msg, 0, sizeof(msg));//clear the buffer
    strcpy(msg, message.c_str());
    send(clientSd, (char*)&msg, strlen(msg), 0);
}

int Ethernet::recieveMsg(std::string& message)
{
    memset(&msg, 0, sizeof(msg));//clear the buffer
    int bytesRead = recv(clientSd, (char*)&msg, sizeof(msg), 0);   
    if(bytesRead > 0)
    {
        // memcpy((void*)message, msg, sizeof(msg));
        return bytesRead;
    }
    else
    {
        return -1;
    }
}

// Send function
int Ethernet::sendAll(int sockfd, const char* data, int size) {
    int totalSent = 0;
    while (totalSent < size) {
        int sent = send(sockfd, data + totalSent, size - totalSent, 0);
        if (sent <= 0) return sent;
        totalSent += sent;
    }
    return totalSent;
}