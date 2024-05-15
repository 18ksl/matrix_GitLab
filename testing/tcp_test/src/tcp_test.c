#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>

#define PORT 8080

void tcp_server(void);
void tcp_client(void);

int main(int argc, char **argv) {
    if(argv[1] == NULL){
        printf("Please provide the program with an argument:\n'0':\tServer\n'1':\tClient\n");
        perror("narg");
        exit(EXIT_FAILURE);
    }
    switch(argv[1][0]){
        case '0':
            tcp_server();
            break;
        case '1':
            tcp_client();
            break;
        default:
            printf("Invalid Argument\n");
            break;
    }

    return 0;
}

void tcp_client(void){
    int status, valread, client_fd;
    struct  sockaddr_in serv_addr;
    char *hello = "Hello from Client";
    char buffer[1024] = {0};

    if((client_fd = socket(AF_INET, SOCK_STREAM, 0)) < 0){
        perror("socket");
        exit(EXIT_FAILURE);
    }

    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(PORT);

    if(inet_pton(AF_INET, "127.0.0.1", &serv_addr.sin_addr) <= 0){
        perror("invalid address");
        exit(EXIT_FAILURE);
    }

    if((status = connect(client_fd, (struct sockaddr*)&serv_addr, sizeof(serv_addr))) < 0){
        perror("connection failed");
        exit(EXIT_FAILURE);
    }

    send(client_fd, hello, strlen(hello), 0);
    printf("hello sent\n");
    valread = read(client_fd, buffer, 1023);
    printf("%s\n", buffer);
    close(client_fd);

}

void tcp_server(void){

    int server_fd, new_socket;
    ssize_t valread;
    struct sockaddr_in address;
    int opt = 1;
    socklen_t addrlen = sizeof(address);
    char buffer[1024] = {0};
    char *hello = "Hello from Server";

    if((server_fd = socket(AF_INET, SOCK_STREAM, 0)) < 0){
        perror("socket failed");
        exit(EXIT_FAILURE);
    }

    if(setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt))){
        perror("setsockopt");
        exit(EXIT_FAILURE);
    }

    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(PORT);
    
    if(bind(server_fd, (struct sockaddr*)&address, sizeof(address)) < 0 ){
        perror("bind failed");
        exit(EXIT_FAILURE);
    }

    if(listen(server_fd, 3) < 0){
        perror("listen");
        exit(EXIT_FAILURE);
    }
    if((new_socket = accept(server_fd, (struct sockaddr*)&address, &addrlen)) < 0){
        perror("accept");
        exit(EXIT_FAILURE);
    }

    valread = read(new_socket, buffer, 1023);
    printf("%s\n", buffer);
    send(new_socket, hello, strlen(hello), 0);
    printf("Hello sent\n");
    close(new_socket);
    close(server_fd);
}

