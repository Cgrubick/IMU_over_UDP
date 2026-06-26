#include <arpa/inet.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define FPGA_PORT 512
#define BUFF_SIZE 256

int main(int argc, char const* argv[]){

    int udp_rx_socket;
    struct sockaddr_in fpga_addr;
    struct sockaddr_in host_addr = {.sin_family = AF_INET, 
                                    .sin_addr.s_addr = INADDR_ANY,
                                    .sin_port = htons(FPGA_PORT)};

    char buffer[BUFF_SIZE];
    if((udp_rx_socket = socket(AF_INET, SOCK_DGRAM, 0)) < 0) {
        printf("error on rx socket\n");
        return -1;
    }

    // bind the socket to the addr
    printf("Binding to socket\n");
    int result = bind(udp_rx_socket, (struct sockaddr *)&host_addr, sizeof(host_addr));
    if (result < 0) { perror("bind"); return -1; }

    socklen_t address_length = sizeof(fpga_addr);
    int bytes_recvieved = recvfrom(udp_rx_socket, buffer, BUFF_SIZE - 1, 0, (struct sockaddr*)&fpga_addr, &address_length); // Will sit for ever if doesnt recv packets
    if (bytes_recvieved < 0) { perror("recvfrom"); return -1; }
    buffer[bytes_recvieved] = '\0';

    printf("IMU Data Recieved from %s: %d -- MESSAGE == %s\n", inet_ntoa(fpga_addr.sin_addr), ntohs(fpga_addr.sin_port), buffer);

    close(udp_rx_socket);

    return 0;
}