package frc.robot.kitbot;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.*;

/** Desktop-only tanh pickup head. Same row-major export convention as pickup-v1. */
final class PickupNet {
    final int inputs,width;
    final double[] weights;
    PickupNet(InputStream in)throws IOException{
        try(in){
            if(in==null)throw new IOException("Missing pickup-v2");
            var words=new String(in.readAllBytes(),StandardCharsets.UTF_8).trim().split("\\s+");
            if(words.length<4||!words[0].equals("sim-pickup-v2"))throw new IOException("Bad pickup header");
            inputs=Integer.parseInt(words[1]);width=Integer.parseInt(words[2]);
            if((inputs!=6&&inputs!=12)||width<1||width>256||words.length!=4+width*(inputs+2))
                throw new IOException("Bad pickup shape");
            weights=new double[words.length-3];
            for(int i=0;i<weights.length;i++){
                weights[i]=Double.parseDouble(words[i+3]);
                if(!Double.isFinite(weights[i]))throw new IOException("Bad pickup weight");
            }
        }
    }
    static PickupNet bundled()throws IOException{
        return new PickupNet(PickupNet.class.getResourceAsStream("/pickup-v2.txt"));
    }
    double[] hidden(double[] x){
        double[] h=new double[width];
        for(int j=0;j<width;j++){
            int base=j*(inputs+1);
            double a=weights[base+inputs];
            for(int i=0;i<inputs;i++)a+=weights[base+i]*x[i];
            h[j]=Math.tanh(a);
        }
        return h;
    }
    double predict(double[] x){
        var h=hidden(x);
        double out=weights[weights.length-1];
        for(int j=0;j<width;j++)out+=weights[width*(inputs+1)+j]*h[j];
        return 1/(1+Math.exp(-out));
    }
}
