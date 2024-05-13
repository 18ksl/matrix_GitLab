#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <libssh/libssh.h>

#define NARVAL "narval.alliancecan.ca"
#define ODPOK  "jchisholm.ooguy.com"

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
    ssh_options_set(session, SSH_OPTIONS_LOG_VERBOSITY, &verbosity);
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

    // char *password = getpass("Password: ");
    // rc = ssh_userauth_password(session, NULL, password);
    rc = ssh_userauth_publickey_auto(session, username, NULL);
    if(rc != SSH_AUTH_SUCCESS){
        fprintf(stderr, "Error authenticating with public key: %s\n",
                ssh_get_error(session));
        // fprintf(stderr, "Authenticate with keyboard:\n");
    }
    else{
        goto AUTH_OK;
    }
    
    rc = ssh_userauth_kbdint(session, username, NULL);


    int nprompts = ssh_userauth_kbdint_getnprompts(session);
    
    printf("Server responded with %d prompts\n", nprompts);
    const char *prompt = ssh_userauth_kbdint_getprompt(session, 0, NULL);
    printf("%s\n", prompt);
    rc = ssh_userauth_kbdint_setanswer(session, 0, "1\r\n");
    int nanswers = ssh_userauth_kbdint_getnanswers(session);
    const char *answer = ssh_userauth_kbdint_getanswer(session, 0);
    printf("Client sent %d answers\n", nanswers);
    printf("%s\n", answer);
    // nprompts = ssh_userauth_kbdint_getnprompts(session);
    // printf("Server responded with %d prompts\n", nprompts);
    // prompt = ssh_userauth_kbdint_getprompt(session, 0, NULL);
    // printf("%s\n", prompt);
    rc = ssh_userauth_kbdint(session, username, NULL);
    // while(rc != SSH_AUTH_SUCCESS);
    while(rc != SSH_AUTH_SUCCESS)
        rc = ssh_userauth_kbdint(session, username, NULL);
    if(rc != SSH_AUTH_SUCCESS){
        // fprintf(stderr, "Error authenticating with keyboard: %s\n",
        //         ssh_get_error(session));
        printf("Failed KBD Auth\n");
        ssh_disconnect(session);
        ssh_free(session);
        exit(EXIT_FAILURE);
    }
AUTH_OK:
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

    rc = ssh_channel_request_exec(channel, "pwd");
    if(rc != SSH_OK){
        // fprintf(stderr, "Error sending command: %s\n",
        //         ssh_get_error(session));
        ssh_channel_close(channel);
        ssh_channel_free(channel);
        ssh_disconnect(session);
        ssh_free(session);
        exit(EXIT_FAILURE);
    }

    int nbytes;
    char buffer[256];
    nbytes = ssh_channel_read(channel, buffer, sizeof(buffer), 0);
    printf("%s\n", buffer);

    ssh_channel_close(channel);
    ssh_channel_free(channel);
    ssh_disconnect(session);
    ssh_free(session);

    return 0;
}

