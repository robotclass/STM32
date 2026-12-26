/*
 * html.h
 *
 *  Created on: Feb 25, 2025
 *      Author: oleg.evsegneev@gmail.com
 */

#ifndef INC_HTML_H_
#define INC_HTML_H_

const char *header_auth = "HTTP/1.1 401 Unauthorized\r\nWWW-Authenticate: Basic realm=\"Доступ запрещён\"\r\nContent-Length: 0\r\n\r\n";
const char *header_unauth = "HTTP/1.1 403 Forbidden\r\nContent-Length: 19\r\n\r\n403 - Access Denied";

const char *header_ok = "HTTP/1.1 200 OK\r\n";
const char *header_not_found = "HTTP/1.1 404 Not Found\r\n";
const char *header_text_html = "Content-Type: text/html; charset=utf-8\r\n";
const char *header_text_plain = "Content-Type: text/plain\r\n";
const char *header_length = "Content-Length: %d\r\n";
const char *header_end = "\r\n";

const char *html_header = "<html><head><title>Д-Порт ETH</title></head><body>";
const char *html_css = "<style>body{color:#373737;font-family: Verdana;} .header{font-weight:bold;padding:10px 0;}#loading{position:fixed;top:0;left:0;width:100%;height:100%;background-color:rgba(0,0,0,.5);display:flex;justify-content:center;align-items:center;z-index:1000}.modal{background-color:#fff;padding:20px;border-radius:10px;box-shadow:0 0 10px rgba(0,0,0,.5);text-align:center}</style>";
const char *html_js[] = {
	"<script>",
	"function start_waiting(){setInterval(async()=>{try{let t=await fetch('/status'),e=await t.text();'ok'===e&&(window.location.href='/')}catch(a){}},5e3)}",
	"function post_data(t){let e=[208,209,210,211,186,187,212,213,191,192,193,194,195,196,197,198].reduce((t,e)=>{let a=document.getElementById(e);return a&&(t[e]='checkbox'===a.type?+a.checked:a.value),t},{});e[t]=1;let a=new URLSearchParams(e).toString();fetch('/',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:a}).then(t=>{t.ok&&start_waiting()}).catch(t=>{console.error(t)})}",
	"document.getElementById('form').addEventListener('submit',async function(t){t.preventDefault(),document.getElementById('224').disabled=!0,document.getElementById('226').disabled=!0,document.getElementById('191').disabled=!0;let e=t.submitter.id,a=document.getElementById('loading');a.style.display='flex',post_data(e)});",
	"</script>",
	NULL
};
const char *html_body[] = {
	"<div id=\"loading\" style=\"display:none;\"><div class=\"modal\"><p>Перезагрузка...</p></div></div>", //0
	"<h2>Д-ПОРТ-ETH в.%d.%d</h2><form id=\"form\" action=\"/\" method=\"post\"><table>", //1
	"<tr><td colspan=\"2\" class=\"header\">Сеть</td></tr>", //2
	"<tr><td>DHCP<td><td><input type=\"checkbox\" id=\"212\" value=\"1\" %s>включить</td></tr>", //3
	"<tr><td>MAC адрес<td><td><input type=\"text\" id=\"208\" value=\"%X:%X:%X:%X:%X:%X\" maxlength=\"17\"></td></tr>", //4
	"<tr><td>IP адрес<td><td><input type=\"text\" id=\"209\" value=\"%d.%d.%d.%d\" maxlength=\"15\"></td></tr>", //5
	"<tr><td>Маска сети<td><td><input type=\"text\" id=\"210\" value=\"%d.%d.%d.%d\" maxlength=\"15\"></td></tr>", //6
	"<tr><td>Шлюз<td><td><input type=\"text\" id=\"211\" value=\"%d.%d.%d.%d\" maxlength=\"15\"></td></tr>", //7
	"<tr><td colspan=\"2\" class=\"header\">HTTP</td></tr>", //8
	"<tr><td>Пользователь<td><td><input type=\"text\" id=\"186\" value=\"%s\" maxlength=\"15\"></td></tr>", //9
	"<tr><td>Пароль<td><td><input type=\"text\" id=\"187\" value=\"%s\" maxlength=\"15\"></td></tr>", //10
	"<tr><td class=\"header\">MQTT<td><td><input type=\"checkbox\" id=\"213\" value=\"1\" %s>включить</td></tr>", //11
	"<tr><td>Тема подписки<td><td><input type=\"text\" id=\"192\" value=\"%s\" maxlength=\"15\"></td></tr>", //12
	"<tr><td>Тема публикации<td><td><input type=\"text\" id=\"193\" value=\"%s\" maxlength=\"15\"></td></tr>", //13
	"<tr><td>Порт<td><td><input type=\"text\" id=\"194\" value=\"%d\" maxlength=\"4\"></td></tr>", //14
	"<tr><td>IP брокера<td><td><input type=\"text\" id=\"195\" value=\"%d.%d.%d.%d\" maxlength=\"15\"></td></tr>", //15
	"<tr><td>ID клиента<td><td><input type=\"text\" id=\"196\" value=\"%s\" maxlength=\"8\"></td></tr>", //16
	"<tr><td>Пользователь<td><td><input type=\"text\" id=\"197\" value=\"%s\" maxlength=\"15\"></td></tr>", //17
	"<tr><td>Пароль<td><td><input type=\"text\" id=\"198\" value=\"%s\" maxlength=\"15\"></td></tr>", //18
	"<tr><td><button id=\"224\" value=\"1\">Сохранить</button>&nbsp;<button id=\"226\" value=\"1\">Сброс EEPROM</button>&nbsp;<button id=\"191\" value=\"1\">Перезагрузка</button></td></tr></table></form>" //19
};
const char *html_footer = "</body></html>";
const char *html_status_ok = "ok";

const char *html_not_found = "404 - Favicon not found";
const char *html_error = "error";

#endif /* INC_HTML_H_ */
