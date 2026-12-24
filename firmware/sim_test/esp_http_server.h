// The part of ESP-IDF's web server and FreeRTOS mutex that the sketches use, on one thread.
#pragma once
#include "Arduino.h"
#include <map>
typedef int esp_err_t; typedef void* httpd_handle_t; typedef int SemaphoreHandle_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define HTTP_GET 1
#define HTTP_POST 3
#define portMAX_DELAY 0
extern int mtxHeld;                       // a second take would hang on the ESP32
inline SemaphoreHandle_t xSemaphoreCreateMutex(){return 1;}
inline void xSemaphoreTake(SemaphoreHandle_t,int){if(mtxHeld++){puts("!! mutex deadlock");exit(1);}}
inline void xSemaphoreGive(SemaphoreHandle_t){mtxHeld--;}
struct httpd_req_t{std::string query,body,type,in;size_t content_len=0,at=0;};
inline int httpd_req_recv(httpd_req_t*r,char*b,size_t n){n=min(min(n,(size_t)500),r->in.size()-r->at);memcpy(b,r->in.data()+r->at,n);r->at+=n;return n;}
struct httpd_uri_t{const char*uri;int method;esp_err_t(*handler)(httpd_req_t*);void*ctx;};
struct httpd_config_t{bool lru_purge_enable;size_t stack_size;int max_uri_handlers;};
#define HTTPD_DEFAULT_CONFIG() httpd_config_t{false,4096,8}
extern std::map<std::string,httpd_uri_t> routes;
inline int httpd_start(httpd_handle_t*,httpd_config_t*){return 0;}
inline int httpd_register_uri_handler(httpd_handle_t,const httpd_uri_t*u){  // one path can have a GET and a POST handler
  std::string k=u->uri;if(u->method==HTTP_POST&&routes.count(k)&&routes[k].method==HTTP_GET)k="POST "+k;routes[k]=*u;return 0;}
inline int httpd_resp_set_type(httpd_req_t*r,const char*t){r->type=t;return 0;}
inline int httpd_resp_set_hdr(httpd_req_t*,const char*,const char*){return 0;}
inline int httpd_resp_send(httpd_req_t*r,const char*b,size_t n){r->body.assign(b,n);return 0;}
inline int httpd_req_get_url_query_str(httpd_req_t*r,char*b,size_t n){if(r->query.empty())return -1;snprintf(b,n,"%s",r->query.c_str());return 0;}
inline int httpd_query_key_value(const char*q,const char*k,char*b,size_t n){std::string s=std::string("&")+q,f=std::string("&")+k+"=";size_t p=s.find(f);if(p==s.npos)return -1;p+=f.size();snprintf(b,n,"%s",s.substr(p,s.find('&',p)-p).c_str());return 0;}
