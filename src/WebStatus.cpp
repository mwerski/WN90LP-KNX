#include "WebStatus.h"
#include "OpenKNX.h"
#include <atomic>
#include <new>

#ifdef OPENKNX_WEBSERVER
    #include "NetworkModule.h"
using OpenKNX::Network::WEB_GET;
using OpenKNX::Network::WebRequest;
using OpenKNX::Network::WebResponse;

// Lesezustand einer Antwort: Position im Schnappschuss (laeuft in der httpd-Task)
struct Reader
{
    std::shared_ptr<const WebStatus::Snapshot> snapshot;
    size_t part = 0;
    size_t pos = 0;
};

static size_t readChunk(void *ctx, uint8_t *buf, size_t maxLen)
{
    Reader *r = static_cast<Reader *>(ctx);
    size_t n = 0;
    while (n < maxLen && r->part < r->snapshot->size())
    {
        const std::string &p = (*r->snapshot)[r->part];
        const size_t take = min(maxLen - n, p.size() - r->pos);
        memcpy(buf + n, p.data() + r->pos, take);
        n += take;
        r->pos += take;
        if (r->pos >= p.size())
        {
            r->part++;
            r->pos = 0;
        }
    }
    return n;
}

// Feste Angaben: werden beim Senden Wert fuer Wert erzeugt, nichts im RAM gehalten
struct MetaReader
{
    WebStatus::MetaWriter fn;
    uint16_t index = 0;
    uint8_t state = 0; // 0 = "[" senden, 1 = Werte, 2 = fertig
    size_t len = 0;
    size_t pos = 0;
    char buf[400];
};

static size_t readMeta(void *ctx, uint8_t *out, size_t maxLen)
{
    MetaReader *r = static_cast<MetaReader *>(ctx);
    size_t n = 0;
    while (n < maxLen)
    {
        if (r->pos >= r->len)
        {
            r->pos = 0;
            r->len = 0;
            if (r->state == 0)
            {
                r->buf[0] = '[';
                r->len = 1;
                r->state = 1;
            }
            else if (r->state == 1)
            {
                const size_t off = r->index ? 1 : 0;
                r->buf[0] = ',';
                const size_t l = r->fn(r->index, r->buf + off, sizeof(r->buf) - off);
                if (l)
                {
                    r->len = off + l;
                    r->index++;
                }
                else
                {
                    r->buf[0] = ']';
                    r->len = 1;
                    r->state = 2;
                }
            }
            else
                break;
        }
        const size_t take = min(maxLen - n, r->len - r->pos);
        memcpy(out + n, r->buf + r->pos, take);
        n += take;
        r->pos += take;
    }
    return n;
}

static void freeMeta(void *ctx)
{
    delete static_cast<MetaReader *>(ctx);
}

// Laufende Downloads; solange einer den Schnappschuss liest, wird kein neuer erstellt
static std::atomic<int> s_readers{0};

static void freeReader(void *ctx)
{
    delete static_cast<Reader *>(ctx);
    s_readers.fetch_sub(1);
}

// Seite im OpenKNX-Layout; Texte als HTML-Entities, damit der Quelltext ASCII bleibt.
// Die Werte rendert das Skript aus /weather.json (nur textContent, kein innerHTML mit Daten).
static const char PAGE[] = R"HTML(<div class='container'>
<h2>Wetterstation</h2>
<p id='wx-state'>Lade Daten&hellip;</p>
<div id='wx-groups'></div>
<style>
#wx-groups table{width:100%;table-layout:fixed;border-collapse:collapse;margin-bottom:1.2em}
#wx-groups col.n{width:56%}
#wx-groups col.v,#wx-groups col.s{width:22%}
#wx-groups h3{margin:1.2em 0 .3em}
#wx-groups td{overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
#wx-groups th{text-align:left;padding:.4em .3em;border-bottom:2px solid #8884}
#wx-groups th.v,#wx-groups th.s{text-align:right}
#wx-groups td{padding:.25em .3em;border-bottom:1px solid #8882}
#wx-groups td.v{text-align:right;white-space:nowrap;font-variant-numeric:tabular-nums}
#wx-groups td.s{text-align:right;white-space:nowrap;opacity:.6}
#wx-groups td.txt{white-space:normal;overflow:visible;text-overflow:clip}
#wx-groups tr.off{opacity:.45}
#wx-groups tr.inv td.v{opacity:.5}
.wx-bad{color:#c33;font-weight:bold}
.wx-w{border-left:5px solid #e6c200;padding:.4em .8em;margin:.6em 0;background:#8881}
.wx-w.l2{border-color:#f08c00}.wx-w.l3{border-color:#d62828}.wx-w.l4{border-color:#7b2cbf}
.wx-w p{margin:.35em 0;white-space:pre-line}
.wx-wt{opacity:.7;font-size:.9em}
.wx-wi{font-style:italic}
</style>
<script>
(function(){
var SYMBOL=['sonnig','bew\u00f6lkt','Schauer','starker Regen','Gewitter','hoher UV-Index'];
var DN=['Tag','Nacht'];
var BOOL={raining:['nein','ja'],night:DN,night_sun:DN,night_civil:DN,night_nautical:DN,night_astro:DN,summer:['Winter','Sommer'],sun_falling:['steigt','f\u00e4llt']};
function num(v,d){return v.toLocaleString('de-DE',{minimumFractionDigits:d,maximumFractionDigits:d});}
function fmt(x,v,t){
  if(v===null||v===undefined)return '\u2013';
  if(t!==undefined)return t;
  if(x.f===3){var m=Math.round(v/60);return Math.floor(m/60)+':'+('0'+m%60).slice(-2)+' h';}
  if(x.k==='weather_symbol')return SYMBOL[v]||String(v);
  if(x.b){var m=BOOL[x.k]||['nein','ja'];return m[v?1:0];}
  return num(v,x.d)+(x.u?' '+x.u:'');
}
function iso(s){if(!s)return '';var d=new Date(s);return isNaN(d)?s:d.toLocaleString('de-DE',{weekday:'short',day:'2-digit',month:'2-digit',hour:'2-digit',minute:'2-digit'});}
function el(t,c,txt){var e=document.createElement(t);if(c)e.className=c;if(txt!==undefined)e.textContent=txt;return e;}
var META=null;
function render(j){
  var st=document.getElementById('wx-state');
  if(!j.values){st.textContent='Warte auf Daten\u2026';return false;}
  // Feste Angaben (Bezeichnung, Gruppe, Einheit, Format) aus /weather-meta.json ergaenzen
  var vals=j.values.map(function(e){var x={},m=META[e.i]||{},k;for(k in m)x[k]=m[k];for(k in e)x[k]=e[k];return x;});
  st.textContent='';
  var parts=[['WN90LP',j.wn90],['SDS011',j.sds],['1-Wire',j.ow],['InfluxDB',j.influx],['Wunderground',j.wu],['DWD',j.dwd]];
  parts.forEach(function(p){
    if(p[1]===undefined)return;
    var s=el('span',(p[1]==='ok'||p[1]==='wartet')?'':'wx-bad',p[0]+': '+p[1]);st.appendChild(s);st.appendChild(document.createTextNode(' \u00b7 '));
  });
  st.appendChild(document.createTextNode('Uhrzeit: '+(j.time?'g\u00fcltig':'unbekannt')+' \u00b7 MQTT: '+(j.mqtt?'verbunden':'aus')+
    ' \u00b7 WLAN '+j.rssi+' dBm \u00b7 Laufzeit '+Math.floor(j.up/3600)+' h \u00b7 Firmware '+j.fw));
  // Neuen Inhalt vollstaendig aufbauen und in einem Schritt austauschen (kein Flackern)
  var old=document.getElementById('wx-groups'),box=el('div');box.id='wx-groups';
  if(j.dwd_list&&j.dwd_list.length){
    if(j.dwd_stale)box.appendChild(el('p','wx-bad','DWD-Abruf gest\u00f6rt, letzter bekannter Stand:'));
    j.dwd_list.forEach(function(w){
      var c=el('div','wx-w l'+w.l);
      c.appendChild(el('strong','',w.h||w.e));
      c.appendChild(el('div','wx-wt',(w.now?'':'Angek\u00fcndigt: ')+iso(w.on)+' \u2013 '+iso(w.ex)));
      if(w.d)c.appendChild(el('p','',w.d));
      if(w.i)c.appendChild(el('p','wx-wi',w.i));
      box.appendChild(c);
    });
  }else if(j.dwd_headline){box.appendChild(el('p','wx-bad',(j.dwd_stale?'Letzter bekannter Stand: ':'')+j.dwd_headline));}
  var groups={},order=[];
  vals.forEach(function(x){if(!groups[x.g]){groups[x.g]=[];order.push(x.g);}groups[x.g].push(x);});
  order.forEach(function(g){
    box.appendChild(el('h3','',g));
    var t=el('table'),cg=el('colgroup'),h=el('tr');
    ['n','v','s'].forEach(function(c){cg.appendChild(el('col',c));});
    t.appendChild(cg);
    [['n','Wert'],['v','aktuell'],['s','zuletzt gesendet']].forEach(function(c){h.appendChild(el('th',c[0],c[1]));});
    t.appendChild(h);
    groups[g].forEach(function(x){
      var r=el('tr',(x.a?'':'off')+(x.v===null||x.o?' inv':''));
      var n=el('td','',x.n+(x.a?'':' (nicht aktiv)')+(x.o?' (veraltet)':''));n.title=n.textContent;r.appendChild(n);
      var tx=(x.t!==undefined||x.ts!==undefined)?' txt':'';
      r.appendChild(el('td','v'+tx,fmt(x,x.v,x.t)));
      r.appendChild(el('td','s'+tx,x.a&&x.s!==null?fmt(x,x.s,x.ts):''));
      t.appendChild(r);
    });
    box.appendChild(t);
  });
  old.parentNode.replaceChild(box,old);
  return true;
}
function poll(){
  fetch('/weather.json',{cache:'no-store'}).then(function(r){return r.json();})
  .then(function(j){setTimeout(poll,render(j)?5000:1000);})
  .catch(function(){document.getElementById('wx-state').textContent='Keine Verbindung';setTimeout(poll,5000);});
}
function loadMeta(){
  fetch('/weather-meta.json').then(function(r){return r.json();})
  .then(function(m){META=m;poll();})
  .catch(function(){document.getElementById('wx-state').textContent='Keine Verbindung';setTimeout(loadMeta,5000);});
}
loadMeta();
})();
</script>
</div>)HTML";

void WebStatus::setup(MetaWriter meta)
{
    openknxNetwork.webserver.addMenuItem("Wetter", "/weather", 10);
    openknxNetwork.webserver.addRoute(WEB_GET, "/weather", [](WebRequest &, WebResponse &res) {
        res.setContentType("text/html");
        res.setLayout(true);
        res.sendStatic(PAGE);
    });
    openknxNetwork.webserver.addRoute(WEB_GET, "/weather-meta.json", [meta](WebRequest &, WebResponse &res) {
        res.setContentType("application/json");
        MetaReader *reader = new (std::nothrow) MetaReader;
        if (!reader)
        {
            res.sendStatic("[]");
            return;
        }
        reader->fn = meta;
        res.sendStream(0, readMeta, freeMeta, reader);
    });
    openknxNetwork.webserver.addRoute(WEB_GET, "/weather.json", [this](WebRequest &, WebResponse &res) {
        _demandUntil = millis() + 15000;
        res.setContentType("application/json");
        // Der Leser haelt den Schnappschuss fest, bis alles gesendet ist; die Hauptschleife kann
        // derweil schon einen neuen erstellen
        Reader *reader = new (std::nothrow) Reader;
        if (reader)
        {
            std::lock_guard<std::mutex> guard(_lock);
            reader->snapshot = _snapshot;
        }
        if (!reader || !reader->snapshot)
        {
            delete reader;
            res.sendStatic("{}");
            return;
        }
        s_readers.fetch_add(1);
        res.sendStream(0, readChunk, freeReader, reader);
    });
}

bool WebStatus::due(bool allowBuild)
{
    // Nur solange die Seite abgefragt wird (15 s nach der letzten Anfrage), sonst Speicher freigeben
    if (_demandUntil == 0 || (int32_t)(_demandUntil - millis()) <= 0)
    {
        if (_haveSnapshot)
        {
            std::lock_guard<std::mutex> guard(_lock);
            _snapshot.reset();
            _haveSnapshot = false;
        }
        return false;
    }
    // Ohne Schnappschuss sofort, sonst alle 10 s und nur, wenn niemand mehr den alten liest
    if (!allowBuild || s_readers.load() > 0)
        return false;
    if (_haveSnapshot && !delayCheck(_lastBuild, 10000))
        return false;
    _lastBuild = millis();
    // Alten Stand vor dem Erstellen freigeben (nie zwei im Speicher); Anfragen in dieser Zeit
    // erhalten "{}", die Seite fragt dann nach 1 s erneut
    std::lock_guard<std::mutex> guard(_lock);
    _snapshot.reset();
    _haveSnapshot = false;
    return true;
}

void WebStatus::update(std::shared_ptr<const Snapshot> snapshot)
{
    if (!snapshot)
        return;
    std::lock_guard<std::mutex> guard(_lock);
    _snapshot = std::move(snapshot);
    _haveSnapshot = true;
}

#else

void WebStatus::setup(MetaWriter) {}
bool WebStatus::due(bool) { return false; }
void WebStatus::update(std::shared_ptr<const Snapshot>) {}

#endif
