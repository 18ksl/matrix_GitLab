#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <libssh/libssh.h>

#define NARVAL "narval.alliancecan.ca"
#define ODPOK  "jchisholm.ooguy.com"

int ssh_auth(ssh_session session, const char **uname);
ssh_channel ssh_cmd(ssh_session session, const char *command);

int main() {
    ssh_session session;
    int rc;
    char buf[256];
    const char *username = "jacob";

    // Create a new SSH session
    session = ssh_new();
    if (session == NULL) {
        fprintf(stderr, "Error creating SSH session\n");
        exit(EXIT_FAILURE);
    }

    // Set options
    int verbosity = SSH_LOG_INFO;
    // Uncomment to get logs
    // ssh_options_set(session, SSH_OPTIONS_LOG_VERBOSITY, &verbosity);
    ssh_options_set(session, SSH_OPTIONS_HOST, ODPOK);
    // ssh_options_set(my_ssh_session, SSH_OPTIONS_PORT, PORT);
    // ssh_options_set(my_ssh_session, SSH_OPTIONS_USER, USER);

    rc = ssh_connect(session);
    if(rc != SSH_OK){
        fprintf(stderr, "Error connecting to localhost %s\n",
                ssh_get_error(session));
        ssh_free(session);
        exit(EXIT_FAILURE);
    }

    // verify the servers identity
    if(ssh_session_is_known_server(session) < 0){
        ssh_disconnect(session);
        ssh_free(session);
        exit(EXIT_FAILURE);
    }

    // Authenticate the SSH session
    ssh_auth(session, &username);

    // Create a new channel and send it a command
    ssh_channel channel = ssh_cmd(session, "pwd");

    int nbytes;
    char buffer[256];
    memset(buffer, 0, sizeof(buffer));
    // Read the servers response and print to term
    nbytes = ssh_channel_read(channel, buffer, sizeof(buffer), 0);
    printf("%s\n", buffer);

    // Close the channel after use
    ssh_channel_close(channel);
    ssh_channel_free(channel);

    // Create a new channel and send it a command
    channel = ssh_cmd(session, "ls -a");

    nbytes = 0;
    memset(buffer, 0, sizeof(buffer));
    
    // Read the servers response and print to term
    nbytes = ssh_channel_read(channel, buffer, sizeof(buffer), 0);
    printf("%s\n", buffer);

    // Close the channel after use
    ssh_channel_close(channel);
    ssh_channel_free(channel);

    channel = ssh_channel_new(session);
    if(channel == NULL){
        printf("Failed to open channel\n");
        ssh_disconnect(session);
        ssh_free(session);
        exit(EXIT_FAILURE);
    }

    rc = ssh_channel_open_forward(channel, "127.0.0.1", 8080, "127.0.0.1", 8080);
    printf("opened channel\n");
    ssh_channel_write(channel, "Hello from ssh client", 22);
    printf("wrote to channel\n");
    ssh_channel_read(channel, buffer, 19, 0);
    printf("%s\n", buffer);
    ssh_channel_close(channel);
    ssh_channel_free(channel);

    // Disconnect from the ssh session
    ssh_disconnect(session);
    ssh_free(session);

    return 0;
}



int ssh_auth(ssh_session session, const char **uname){
    int rc;

    // Attempt Public key Authentication
    rc = ssh_userauth_publickey_auto(session, *uname, NULL);
    if(rc != SSH_AUTH_SUCCESS){
        fprintf(stderr, "Error authenticating with public key: %s\n",
                ssh_get_error(session));
    }
    else{
        return rc;
    }
    
    // Attempt keyboard authentication on public key failure
    rc = ssh_userauth_kbdint(session, *uname, NULL);

    // Retrieve the number of prompts given from the server
    int nprompts = ssh_userauth_kbdint_getnprompts(session);
    
    // printf("Server responded with %d prompts\n", nprompts);

    // Retrieve the 0th prompt given by the server
    const char *prompt = ssh_userauth_kbdint_getprompt(session, 0, NULL);
    // Print out the prompt
    printf("%s\n", prompt);
    // Attempt to answer 1 to the prompt (Select Phone Authentication)
    rc = ssh_userauth_kbdint_setanswer(session, 0, "1\r\n");
    // Get the number of answers sent to the server
    int nanswers = ssh_userauth_kbdint_getnanswers(session);
    // Print out the answer sent to the server for continuity
    const char *answer = ssh_userauth_kbdint_getanswer(session, 0);
    printf("Client sent %d answers\n", nanswers);
    printf("%s\n", answer);
    
    // See if the authentication was successfull
    rc = ssh_userauth_kbdint(session, *uname, NULL);
    while(rc != SSH_AUTH_SUCCESS)
        rc = ssh_userauth_kbdint(session, *uname, NULL);
    return rc;
}


ssh_channel ssh_cmd(ssh_session session, const char *command){
    int rc;
    ssh_channel channel = ssh_channel_new(session);
    while(channel == NULL){
        channel = ssh_channel_new(session);
    }
    if(channel == NULL){
        printf("Failed to open channel\n");
        // fprintf(stderr, "Error opening channel: %s\n",
        //         ssh_get_error(channel));
        ssh_disconnect(session);
        ssh_free(session);
        exit(EXIT_FAILURE);
    }

    rc = ssh_channel_open_session(channel);
    if(rc != SSH_OK){
        // fprintf(stderr, "Error opening session: %s\n",
        //         ssh_get_error(session));
        ssh_channel_free(channel);
        ssh_disconnect(session);
        ssh_free(session);
        exit(EXIT_FAILURE);
    }

    rc = ssh_channel_request_exec(channel, command);
    if(rc != SSH_OK){
        // fprintf(stderr, "Error sending command: %s\n",
        //         ssh_get_error(session));
        ssh_channel_close(channel);
        ssh_channel_free(channel);
        ssh_disconnect(session);
        ssh_free(session);
        exit(EXIT_FAILURE);
    }
    return channel;
}
