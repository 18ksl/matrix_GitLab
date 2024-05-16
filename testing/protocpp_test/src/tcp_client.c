#include "main.h"
#include "narval.pb-c.h"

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

    SearchRequest *request = malloc(sizeof(SearchRequest));
    GridPoint start, target;
    grid_point__init(&start);
    grid_point__init(&target);
    start.x = 73;
    target.x = 98;
    search_request__init(request);
    request->start = &start;
    request->target = &target;

    size_t txLen = search_request__get_packed_size(request);
    printf("Buffer Size Required = %ld\n", txLen);
    uint8_t *txBuffer = malloc(txLen);
    printf("Packing Buffer\n");
    search_request__pack(request, txBuffer);

    send(client_fd, txBuffer, txLen, 0);
    printf("Request sent\n");

    valread = read(client_fd, buffer, 1023);
    
    SearchResponse *response = search_response__unpack(NULL, valread, (uint8_t*)buffer);


    if(response->start != NULL && response->target != NULL)
        printf("Search Response: \nStart: %d \nTarget: %d\n", response->start->x, response->target->x);
    else
        printf("Search response did not have start & end idx");

    close(client_fd);

}

