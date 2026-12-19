/**
 * @file beacon_daemon.c
 * @brief LicheeRV Nano 局域网 UDP 广播发现应答守护程序（兜底通道，默认监听 42100 端口）。
 * @details
 * 当局域网路由器拦截或限速 mDNS 组播时，上位机向子网广播地址发送 DRONELAB_DISCOVER 探测包；
 * 本程序以约 200 KiB 内存常驻后台，直接通过内核 ioctl 与 /proc 读取主机名、wlan0 IP/MAC、
 * 无人机编号和机载主控运行状态，零子进程派生回复单行 JSON。
 */

#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <net/if.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#define DEFAULT_BEACON_PORT 42100
#define DEFAULT_CONF_PATH "/etc/drone-lab/beacon.conf"
#define PROBE_MAGIC_PREFIX "DRONELAB_DISCOVER"

static volatile sig_atomic_t g_running = 1;

static void handle_signal(int sig)
{
    (void)sig;
    g_running = 0;
}

/** 剔除字符串首尾空白字符。 */
static void trim_inplace(char *s)
{
    size_t len = strlen(s);
    while (len > 0 && (s[len - 1] == '\n' || s[len - 1] == '\r' || s[len - 1] == ' ' || s[len - 1] == '\t')) {
        s[--len] = '\0';
    }
    size_t start = 0;
    while (s[start] == ' ' || s[start] == '\t') {
        start++;
    }
    if (start > 0) {
        memmove(s, s + start, len - start + 1);
    }
}

/** 从配置文件读取 VEHICLE_ID、SSH_PORT 与 SSH_USER，文件缺失时保持默认值。 */
static void read_beacon_conf(const char *conf_path, int *vehicle_id, int *ssh_port, char *ssh_user, size_t user_cap)
{
    *vehicle_id = 0;
    *ssh_port = 22;
    snprintf(ssh_user, user_cap, "root");

    FILE *fp = fopen(conf_path, "r");
    if (fp == NULL) {
        return;
    }
    char line[256];
    while (fgets(line, sizeof(line), fp) != NULL) {
        trim_inplace(line);
        if (line[0] == '\0' || line[0] == '#') {
            continue;
        }
        char *eq = strchr(line, '=');
        if (eq == NULL) {
            continue;
        }
        *eq = '\0';
        char *key = line;
        char *val = eq + 1;
        trim_inplace(key);
        trim_inplace(val);
        if (strcmp(key, "VEHICLE_ID") == 0) {
            int v = atoi(val);
            if (v >= 0 && v <= 245) {
                *vehicle_id = v;
            }
        } else if (strcmp(key, "SSH_PORT") == 0) {
            int p = atoi(val);
            if (p >= 1 && p <= 65535) {
                *ssh_port = p;
            }
        } else if (strcmp(key, "SSH_USER") == 0 && val[0] != '\0') {
            snprintf(ssh_user, user_cap, "%s", val);
        }
    }
    fclose(fp);
}

/** 通过 ioctl(SIOCGIFADDR) 读取指定网卡当前的 IPv4 地址。 */
static void read_iface_ipv4(int sock_fd, const char *ifname, char *out_ip, size_t cap)
{
    out_ip[0] = '\0';
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", ifname);
    if (ioctl(sock_fd, SIOCGIFADDR, &ifr) == 0) {
        const struct sockaddr_in *addr = (const struct sockaddr_in *)&ifr.ifr_addr;
        if (inet_ntop(AF_INET, &addr->sin_addr, out_ip, (socklen_t)cap) == NULL) {
            out_ip[0] = '\0';
        }
    }
}

/** 读取网卡 MAC 地址（优先 wlan0，回退 eth0/usb1/usb0）。 */
static void read_board_mac(char *out_mac, size_t cap)
{
    static const char *const kIfaces[] = {"wlan0", "eth0", "usb1", "usb0"};
    out_mac[0] = '\0';
    for (size_t i = 0; i < sizeof(kIfaces) / sizeof(kIfaces[0]); ++i) {
        char sys_path[128];
        snprintf(sys_path, sizeof(sys_path), "/sys/class/net/%s/address", kIfaces[i]);
        FILE *fp = fopen(sys_path, "r");
        if (fp == NULL) {
            continue;
        }
        if (fgets(out_mac, (int)cap, fp) != NULL) {
            trim_inplace(out_mac);
            for (char *p = out_mac; *p != '\0'; ++p) {
                *p = (char)tolower((unsigned char)*p);
            }
        }
        fclose(fp);
        if (out_mac[0] != '\0' && strcmp(out_mac, "00:00:00:00:00:00") != 0) {
            return;
        }
        out_mac[0] = '\0';
    }
}

/** 遍历 /proc/<pid>/comm 判断指定进程名是否正在运行（零子进程开销）。 */
static bool is_process_running(const char *target_comm)
{
    DIR *dir = opendir("/proc");
    if (dir == NULL) {
        return false;
    }
    bool found = false;
    struct dirent *entry = NULL;
    while ((entry = readdir(dir)) != NULL) {
        if (!isdigit((unsigned char)entry->d_name[0])) {
            continue;
        }
        char comm_path[300];
        snprintf(comm_path, sizeof(comm_path), "/proc/%s/comm", entry->d_name);
        FILE *fp = fopen(comm_path, "r");
        if (fp == NULL) {
            continue;
        }
        char comm[64] = {0};
        if (fgets(comm, sizeof(comm), fp) != NULL) {
            trim_inplace(comm);
            if (strcmp(comm, target_comm) == 0) {
                found = true;
            }
        }
        fclose(fp);
        if (found) {
            break;
        }
    }
    closedir(dir);
    return found;
}

/** 将字符串安全转义并写入 JSON 输出缓冲区。 */
static size_t json_escape(const char *src, char *dst, size_t dst_cap)
{
    if (dst_cap == 0) {
        return 0;
    }
    size_t out = 0;
    for (size_t i = 0; src[i] != '\0' && out + 2 < dst_cap; ++i) {
        unsigned char ch = (unsigned char)src[i];
        if (ch == '"' || ch == '\\') {
            if (out + 3 >= dst_cap) {
                break;
            }
            dst[out++] = '\\';
            dst[out++] = (char)ch;
        } else if (ch >= 0x20) {
            dst[out++] = (char)ch;
        }
    }
    dst[out] = '\0';
    return out;
}

int main(int argc, char **argv)
{
    int listen_port = DEFAULT_BEACON_PORT;
    const char *conf_path = DEFAULT_CONF_PATH;
    bool once = false;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            listen_port = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--conf") == 0 && i + 1 < argc) {
            conf_path = argv[++i];
        } else if (strcmp(argv[i], "--once") == 0) {
            once = true;
        }
    }
    if (listen_port < 1 || listen_port > 65535) {
        fprintf(stderr, "invalid port: %d\n", listen_port);
        return 2;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    int sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd < 0) {
        perror("socket");
        return 1;
    }

    int opt = 1;
    (void)setsockopt(sock_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    (void)setsockopt(sock_fd, SOL_SOCKET, SO_BROADCAST, &opt, sizeof(opt));

    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons((uint16_t)listen_port);
    if (bind(sock_fd, (const struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        perror("bind");
        close(sock_fd);
        return 1;
    }

    while (g_running) {
        char rx_buf[512];
        struct sockaddr_in peer_addr;
        socklen_t peer_len = sizeof(peer_addr);
        ssize_t n = recvfrom(sock_fd, rx_buf, sizeof(rx_buf) - 1, 0, (struct sockaddr *)&peer_addr, &peer_len);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        rx_buf[n] = '\0';
        if (strncmp(rx_buf, PROBE_MAGIC_PREFIX, strlen(PROBE_MAGIC_PREFIX)) != 0) {
            continue;
        }

        int vehicle_id = 0;
        int ssh_port = 22;
        char ssh_user[64] = "root";
        read_beacon_conf(conf_path, &vehicle_id, &ssh_port, ssh_user, sizeof(ssh_user));

        char raw_host[128] = {0};
        if (gethostname(raw_host, sizeof(raw_host) - 1) != 0) {
            snprintf(raw_host, sizeof(raw_host), "licheervnano");
        }
        raw_host[sizeof(raw_host) - 1] = '\0';

        char wlan_ip[INET_ADDRSTRLEN] = {0};
        char usb_ip[INET_ADDRSTRLEN] = {0};
        read_iface_ipv4(sock_fd, "wlan0", wlan_ip, sizeof(wlan_ip));
        read_iface_ipv4(sock_fd, "usb1", usb_ip, sizeof(usb_ip));
        if (usb_ip[0] == '\0') {
            read_iface_ipv4(sock_fd, "usb0", usb_ip, sizeof(usb_ip));
        }

        char mac[32] = {0};
        read_board_mac(mac, sizeof(mac));
        bool onboard_running = is_process_running("drone-onboard");

        char esc_host[256];
        char esc_user[128];
        json_escape(raw_host, esc_host, sizeof(esc_host));
        json_escape(ssh_user, esc_user, sizeof(esc_user));

        char resp[768];
        int resp_len = snprintf(
            resp,
            sizeof(resp),
            "{\"schema\":1,\"type\":\"drone_beacon\",\"board\":\"licheervnano\",\"arch\":\"riscv64\","
            "\"hostname\":\"%s\",\"vehicle\":%d,\"wlan_ip\":\"%s\",\"usb_ip\":\"%s\","
            "\"mac\":\"%s\",\"ssh_port\":%d,\"ssh_user\":\"%s\","
            "\"onboard_running\":%s}\n",
            esc_host,
            vehicle_id,
            wlan_ip,
            usb_ip,
            mac,
            ssh_port,
            esc_user,
            onboard_running ? "true" : "false"
        );
        if (resp_len > 0 && (size_t)resp_len < sizeof(resp)) {
            (void)sendto(sock_fd, resp, (size_t)resp_len, 0, (const struct sockaddr *)&peer_addr, peer_len);
        }
        if (once) {
            break;
        }
    }

    close(sock_fd);
    return 0;
}
