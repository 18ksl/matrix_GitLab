
#include "main.h"
#include "narval.pb-c.h"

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
    
    printf("Socket Connected\n");
    // Receive Request
    valread = read(new_socket, buffer, 1023);
    printf("Data Received\n");
    SearchRequest * request = search_request__unpack(NULL, valread, (uint8_t*)buffer);
    if(request->start != NULL && request->target != NULL)
        printf("Search Request: \nStart: %d \nTarget: %d\n", request->start->x, request->target->x);
    else
        printf("Search request did not have start & end idx");

    // Respond to request
    SearchResponse * response = malloc(sizeof(SearchResponse));
    search_response__init(response);
    response->target = request->target;
    response->start = request->start;
    size_t resSize = search_response__get_packed_size(response);
    uint8_t * txBuffer = malloc(resSize);
    search_response__pack(response, txBuffer);
    send(new_socket, txBuffer, resSize, 0);
    printf("Res sent\n");
    close(new_socket);
    close(server_fd);
}

