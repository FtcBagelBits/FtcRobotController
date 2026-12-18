package bob;

/** Signed trigger is R2 minus L2. Lab recordings without analog input need only four columns. */
record Input(double forward,double right,double turn,int keys,double trigger) {
    static final int IN=1, REVERSE=2, AUTO=4, FIRE=8, TIP=16, BLIND=32, HALF=64, ODO=128, JAM=256;
    static final int L1=512, CROSS=1024, SQUARE=2048, MORE=4096, FEWER=8192, NUDGE_UP=16384, NUDGE_DOWN=32768;
    static final Input IDLE=new Input(0,0,0,0);
    Input(double forward,double right,double turn,int keys){
        this(forward,right,turn,keys,(keys&REVERSE)!=0?-1:(keys&IN)!=0?1:0);
    }
    Input {
        for(double x:new double[]{forward,right,turn,trigger})
            if(!Double.isFinite(x)||Math.abs(x)>1) throw new IllegalArgumentException("Invalid stick or trigger");
        if(keys<0||keys>65535) throw new IllegalArgumentException("Unknown input");
    }
    boolean held(int key){return (keys&key)!=0;}
    String line(){return forward+","+right+","+turn+","+keys+","+trigger;}
    static Input parse(String s){
        String[] a=s.strip().split(",");
        if(a.length!=4 && a.length!=5) throw new IllegalArgumentException("Expected sticks, buttons and optional trigger");
        double f=Double.parseDouble(a[0]), r=Double.parseDouble(a[1]), t=Double.parseDouble(a[2]);
        int bits=Integer.parseInt(a[3]);
        return a.length==4 ? new Input(f,r,t,bits) : new Input(f,r,t,bits,Double.parseDouble(a[4]));
    }
}
