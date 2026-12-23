// Keeps the important log lines for GET /log, also across a crash.
#pragma once

#include <esp_http_server.h>

void log_store_start(); // before anything that logs
esp_err_t log_store_handle_get(httpd_req_t *req);
