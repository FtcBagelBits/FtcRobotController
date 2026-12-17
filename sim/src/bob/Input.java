package bob;

/** Button bitmask permits exact recording, including one-tick events. */
record Input(double forward,double right,double turn,int keys) {
    static final int IN=1, REVERSE=2, AUTO=4, FIRE=8, TIP=16, BLIND=32, HALF=64, ODO=128, JAM=256;
    static final Input IDLE=new Input(0,0,0,0);
    Input {
        for(double x:new double[]{forward,right,turn})
            if(!Double.isFinite(x)||Math.abs(x)>1) throw new IllegalArgumentException("Invalid stick");
        if(keys<0||keys>511) throw new IllegalArgumentException("Unknown input");
    }
    boolean held(int key){return (keys&key)!=0;}
    String line(){return forward+","+right+","+turn+","+keys;}
    static Input parse(String s){
        String[] a=s.strip().split(",");
        if(a.length!=4) throw new IllegalArgumentException("Expected forward,right,turn,buttons");
        return new Input(Double.parseDouble(a[0]),Double.parseDouble(a[1]),Double.parseDouble(a[2]),Integer.parseInt(a[3]));
    }
}
