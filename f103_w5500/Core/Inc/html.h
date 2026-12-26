/*
 * html.h
 *
 *  Created on: Feb 25, 2025
 *      Author: oleg.evsegneev@gmail.com
 */

#ifndef INC_HTML_H_
#define INC_HTML_H_

const char *html_header = "<html><head><title>Д-Порт ETH</title></head><body>";
const char *html_css = "<style>body{color:#373737;font-family: Verdana;} .header{font-weight:bold;padding:10px 0;}#loading{position:fixed;top:0;left:0;width:100%;height:100%;background-color:rgba(0,0,0,.5);display:flex;justify-content:center;align-items:center;z-index:1000}.modal{background-color:#fff;padding:20px;border-radius:10px;box-shadow:0 0 10px rgba(0,0,0,.5);text-align:center}</style>";
const char *html_js[] = {
	"<script>",
	"function start_waiting(){setInterval(async()=>{try{let t=await fetch('/status'),e=await t.text();'ok'===e&&(window.location.href='/')}catch(a){}},5e3)}",
	"function post_data(t){let e=t==224?[208,209,210,211,186,187,212,213,192,193,194,195,196,197,198].reduce((t,e)=>{let a=document.getElementById(e);return a&&(t[e]='checkbox'===a.type?+a.checked:a.value),t},{}):{};if(t==224&&document.getElementById('199').checked)e[199]=1;e[t]=1;let a=new URLSearchParams(e).toString();fetch('/',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:a}).then(t=>{t.ok?start_waiting():(alert('Ошибка проверки параметров или записи EEPROM'),location.reload())}).catch(t=>{alert('Нет подтверждения сохранения');location.reload()})}",
	"document.getElementById('form').addEventListener('submit',async function(t){t.preventDefault();if(t.submitter.id==='226'&&!confirm('Сбросить настройки?'))return;document.getElementById('224').disabled=!0,document.getElementById('226').disabled=!0,document.getElementById('191').disabled=!0;let e=t.submitter.id,a=document.getElementById('loading');a.style.display='flex',post_data(e)});",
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
	"<tr><td>Пользователь<td><td><input type=\"text\" id=\"186\" value=\"%s\" maxlength=\"14\"></td></tr>", //9
	"<tr><td>Пароль<td><td><input type=\"password\" id=\"187\" autocomplete=\"new-password\" placeholder=\"Без изменений\" maxlength=\"14\"></td></tr>", //10
	"<tr><td class=\"header\">MQTT<td><td><input type=\"checkbox\" id=\"213\" value=\"1\" %s>включить</td></tr>", //11
	"<tr><td>Тема подписки<td><td><input type=\"text\" id=\"192\" value=\"%s\" maxlength=\"15\"></td></tr>", //12
	"<tr><td>Тема публикации<td><td><input type=\"text\" id=\"193\" value=\"%s\" maxlength=\"15\"></td></tr>", //13
	"<tr><td>Порт<td><td><input type=\"text\" id=\"194\" value=\"%d\" maxlength=\"5\"></td></tr>", //14
	"<tr><td>IP брокера<td><td><input type=\"text\" id=\"195\" value=\"%d.%d.%d.%d\" maxlength=\"15\"></td></tr>", //15
	"<tr><td>ID клиента<td><td><input type=\"text\" id=\"196\" value=\"%s\" maxlength=\"7\"></td></tr>", //16
	"<tr><td>Пользователь<td><td><input type=\"text\" id=\"197\" value=\"%s\" maxlength=\"15\"></td></tr>", //17
	"<tr><td>Пароль<td><td><input type=\"password\" id=\"198\" autocomplete=\"new-password\" placeholder=\"Без изменений\" maxlength=\"15\"></td></tr>", //18
	"<tr><td colspan=\"3\"><label><input type=\"checkbox\" id=\"199\">Очистить пароль MQTT</label></td></tr><tr><td><button id=\"224\" value=\"1\">Сохранить</button>&nbsp;<button id=\"226\" value=\"1\">Сброс EEPROM</button>&nbsp;<button id=\"191\" value=\"1\">Перезагрузка</button></td></tr></table></form>" //19
};
const char *html_footer = "</body></html>";
#endif
