// crt_popen.c

#include <iostream>
#include <stdio.h>
#include <stdlib.h>

int main()
{
    // Open terminal
    // Wait for login and node allocation
    // Run commands in terminal
    std::system("terminator");
    char psBuffer[64];
    FILE *pPipe;
    if ((pPipe = popen("ps -A | grep bash --color=always | awk '{print $2}' | awk -F '/' '{print $2}'","r")) == NULL) // run command so it writes output to a pip.
        exit(1);

    fgets(psBuffer, 64, pPipe);
    int val=0;
    val=atoi(psBuffer);
        
    std::string command= "ssh narval /dev/pts/";
    command+=std::to_string(val);
    std::system(command.c_str());
    
    return 0;
}
