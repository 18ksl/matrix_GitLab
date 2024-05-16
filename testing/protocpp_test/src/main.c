#include "main.h"
#include "narval.pb-c.h"


int main(int argc, char **argv) {
    // if(argc == 1) exit(EXIT_FAILURE);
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

