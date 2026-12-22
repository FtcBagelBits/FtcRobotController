package bob;

import com.sun.net.httpserver.*;
import java.io.*;
import java.net.*;
import java.nio.file.*;
import java.util.*;
import java.util.concurrent.*;
import org.firstinspires.ftc.teamcode.pollen.PollenConfig;
import static java.nio.charset.StandardCharsets.UTF_8;
import static bob.Setup.*;

/** Local only. The browser asks for fixed-length groups of ticks. A missing client
 * cannot leave a background simulation driving or feeding indefinitely. */
public final class Main {
    private final String token=UUID.randomUUID().toString();
    private final Map<String,Session> sessions=new ConcurrentHashMap<>();
    private final Semaphore computing=new Semaphore(1);
    private HttpServer server;
    private String address;
    private static class Session {
        final World world;
        final Pilot pilot=new Pilot();
        volatile long last=System.nanoTime();
        Session(World w){world=w;}
    }
    public static void main(String[] args) throws Exception {
        Locale.setDefault(Locale.ROOT);
        if(args.length==0 || args[0].startsWith("--")) {
            new Main().start(!Arrays.asList(args).contains("--no-browser"));
            return;
        }
        Setup cfg=Setup.standard('R',31452);
        switch(args[0]){
            case "test" -> Checks.run();
            case "compare" -> System.out.print(Report.compareTape(Files.readString(Path.of(args[1]))));
            case "batch" -> System.out.print(Report.batch(args.length>2?Setup.parse(args[2]):cfg,
                    args.length>1?Integer.parseInt(args[1]):30));
            case "auto" -> System.out.print(Report.autoPhases(Setup.parse(args[1])));
            case "demo" -> System.out.print(Report.tape(Report.run(args.length>1?Setup.parse(args[1]):cfg)));
            case "replay","frames" -> {
                boolean all=args[0].equals("frames");
                StringBuilder out=new StringBuilder();
                World w=Report.replay(Files.readString(Path.of(args[1])),all,out);
                if(all)System.out.print(out);
                else{
                    System.out.println(Report.columns+"\n"+Report.summary(w));
                    System.out.println("ticks="+w.tick+" digest="+Report.hash(Report.tape(w)+Report.frame(w)+w.events));
                    System.out.println("Wait ticks "+w.waits);
                }
            }
            default -> throw new IllegalArgumentException("Use test, demo, auto, replay, frames, compare or batch");
        }
    }
    void start(boolean open)throws Exception{
        server=HttpServer.create(new InetSocketAddress("127.0.0.1",0),8);
        address="http://127.0.0.1:"+server.getAddress().getPort();
        server.createContext("/",this::handle);
        server.setExecutor(Executors.newFixedThreadPool(5));
        server.start();
        String url=address+"/#"+token;
        System.out.println(BUILD+" / "+PollenConfig.BUILD+"  •  Local simulator only\n"+url+"\nLeave this window open. Ctrl+C to quit.");
        if(open)try{
            String os=System.getProperty("os.name","");
            if(os.startsWith("Mac")) new ProcessBuilder("open",url).start();
            else if(os.startsWith("Windows")) new ProcessBuilder("rundll32","url.dll,FileProtocolHandler",url).start();
            else if(System.getenv("DISPLAY")!=null) new ProcessBuilder("xdg-open",url).start();
        }catch(IOException ex){System.out.println("Open the link above in your browser.");}
    }
    private void handle(HttpExchange x)throws IOException {
        try(x){
            String route=x.getRequestURI().getPath();
            var h=x.getRequestHeaders();
            if(!address.equals("http://"+h.getFirst("Host"))){send(x,403,"Invalid origin");return;}
            if(x.getRequestMethod().equals("GET")){
                String name=switch(route){case "/"->"index.html";case "/app.js","/style.css","/field.js","/recording.js","/controls.js","/scene.js","/review.js","/cad.js"->route.substring(1);default->null;};
                if(name==null){send(x,404,"Unknown file");return;}
                String type=name.endsWith("css")?"text/css":name.endsWith("js")?"text/javascript":"text/html";
                x.getResponseHeaders().set("Content-Type",type+"; charset=UTF-8");
                try(InputStream file=Main.class.getResourceAsStream("/web/"+name)){
                    if(file==null){send(x,404,"Rebuild with web assets");return;}
                    send(x,200,new String(file.readAllBytes(),UTF_8));
                }
                return;
            }
            if(!"POST".equals(x.getRequestMethod()) || !address.equals(h.getFirst("Origin"))
                    ||!token.equals(h.getFirst("X-Bob"))){send(x,403,"Reopen the link printed by the launcher.");return;}
            byte[] data=x.getRequestBody().readNBytes(800001);
            if(data.length>800000){send(x,413,"File too large");return;}
            // Keep the team's geometry behind the existing local session checks.
            if(route.equals("/model")){
                byte[] model=LocalModel.read();
                if(model==null){send(x,404,"Local V4 model unavailable");return;}
                x.getResponseHeaders().set("Content-Type","application/octet-stream");
                sendBytes(x,200,model);
                return;
            }
            String body=new String(data,UTF_8);
            if(route.equals("/quit")){
                send(x,200,"Stopped");
                new Thread(()->{server.stop(1);System.exit(0);}).start();
                return;
            }
            String result;
            try{result=process(route,body);}
            catch(IllegalArgumentException|IndexOutOfBoundsException ex){send(x,400,"Check input. "+ex.getMessage());return;}
            catch(IllegalStateException ex){send(x,409,ex.getMessage());return;}
            catch(RuntimeException ex){
                System.err.println("Simulator request failed: "+ex.getClass().getSimpleName());
                send(x,500,"Simulator request failed. Pause and retry.");return;
            }
            send(x,200,result);
        }
    }
    private String process(String route,String body){
        if(route.equals("/defaults"))return Report.defaults();
        if(route.equals("/bindings")){
            // Java chooses a fresh loopback port on each launch, so browser
            // localStorage would discard key assignments between sessions.
            try {
                if(body.length()>1024||!body.matches("[a-zA-Z0-9,._-]*"))
                    throw new IllegalArgumentException("Invalid bindings");
                // Native macOS preferences ignore java.util.prefs.userRoot.
                // Browser tests use a temporary directory across server restarts.
                String dir=System.getProperty("bob.bindingsDir");
                if(dir!=null){
                    Path file=Path.of(dir,"controls1.txt");
                    if(body.isEmpty())return Files.exists(file)?Files.readString(file):"";
                    Files.writeString(file,body);
                    return "Saved";
                }
                var prefs=java.util.prefs.Preferences.userRoot().node("org/biobuzz/boblab");
                if(body.isEmpty())return prefs.get("controls1","");
                prefs.put("controls1",body);prefs.flush();
                return "Saved";
            } catch(java.util.prefs.BackingStoreException|IOException|SecurityException e){
                throw new IllegalStateException("Cannot access local control preferences.");
            }
        }
        if(route.equals("/compare"))return Report.compareTape(body);
        if(route.equals("/batch")){
            if(!computing.tryAcquire())throw new IllegalStateException("A batch is already running.");
            try{
                String[] p=body.split("\\n");
                return Report.batch(Setup.parse(p[0]),Math.min(30,Integer.parseInt(p[1])));
            }finally{computing.release();}
        }
        if(route.equals("/replay")){
            StringBuilder out=new StringBuilder();
            Report.replay(body,true,out);
            return out.toString();
        }
        if(route.equals("/new")){
            sessions.values().removeIf(s->System.nanoTime()-s.last>3600_000_000_000L);
            if(sessions.size()>=40) throw new IllegalStateException("Restart the local app to clear idle sessions.");
            var w=new World(Setup.parse(body));
            String id=UUID.randomUUID().toString();
            sessions.put(id,new Session(w));
            return id+"\n"+BUILD+" "+PollenConfig.BUILD+"\n"+Report.frame(w);
        }
        String[] p=body.split("\\n");
        Session session=sessions.get(p[0]);
        if(session==null)throw new IllegalStateException("Session ended. Reset to begin again.");
        synchronized(session){
            World w=session.world;
            session.last=System.nanoTime();
            return switch(route) {
                case "/drop" -> {sessions.remove(p[0]);yield "OK";}
                case "/tape" -> Report.tape(w);
                case "/step" -> {
                    if(w.tick!=Integer.parseInt(p[1]))throw new IllegalStateException("Tick mismatch. Reset this run.");
                    int ticks=Integer.parseInt(p[2]);
                    if(ticks<1||ticks>8)throw new IllegalArgumentException("Tick count");
                    boolean demo=Set.of("demo","demo-in","demo-out").contains(p[3]);
                    if(p.length!=(demo?4:3+ticks))throw new IllegalArgumentException("Expected one input per tick");
                    // Validate the entire request before changing the world or tape.
                    Input[] samples=new Input[ticks];
                    if(!demo)for(int j=0;j<ticks;j++)samples[j]=Input.parse(p[3+j]);
                    StringBuilder frames=new StringBuilder();
                    for(int j=0;j<ticks && w.tick<w.cfg.limit();j++){
                        Input use=demo?session.pilot.drive(w):samples[j];
                        if(!w.cfg.robot()&&demo&&!"demo".equals(p[3])){
                            int bits=p[3].equals("demo-in")?use.keys()|Input.IN:use.keys()&~Input.IN;
                            use=new Input(use.forward(),use.right(),use.turn(),bits);
                        }
                        w.step(use);
                        frames.append(Report.snapshot(w)).append('\n');
                    }
                    yield frames.toString();
                }
                default -> throw new IllegalArgumentException("Unknown command");
            };
        }
    }
    static void send(HttpExchange x,int code,String text)throws IOException{
        sendBytes(x,code,text.getBytes(UTF_8));
    }
    static void sendBytes(HttpExchange x,int code,byte[] buf)throws IOException{
        var h=x.getResponseHeaders();
        h.putIfAbsent("Content-Type",List.of("text/plain; charset=UTF-8"));
        h.set("Cache-Control","no-store");
        h.set("Referrer-Policy","no-referrer");
        h.set("X-Content-Type-Options","nosniff");
        h.set("Content-Security-Policy","default-src 'self'; style-src 'self' 'unsafe-inline'; object-src 'none'; frame-ancestors 'none'");
        x.sendResponseHeaders(code,buf.length);
        x.getResponseBody().write(buf);
    }
}
