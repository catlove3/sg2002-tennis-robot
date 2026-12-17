            // One physical ball throughout. This stage can see only detector
            // boxes, not the ball position or correctness labels. Noise keys
            // are outside the original image channels and are paired by event.
            struct TestChannel {
                double loss, jitter, scale, pair, dx, height_bias, dy;
                static double value(const char* k) {
                    const char* x=getenv(k);
                    return x ? atof(x) : 0.;
                }
                TestChannel():loss(value("MISS_BALL")),jitter(value("PIXEL_SD")),
                    scale(value("WIDTH_BIAS")),pair(value("ECHO_RATE")),dx(value("OFFSET_X")),
                    height_bias(value("HEIGHT_BIAS")),dy(value("OFFSET_Y")) {}
            };
            static const TestChannel channel;
            const int variant=1800000+eid;
            if(channel.loss>0 && noise.uniform(variant,510)<channel.loss) {
                frame=Frame{};
            } else if(!frame.bounds.empty() &&
                      (channel.pair>0 || channel.scale || channel.jitter || channel.dx || channel.height_bias || channel.dy)) {
                auto input=frame.bounds;
                frame.bounds.clear(); frame.raw.clear(); frame.points.clear();
                auto emit=[&](double cx,double w,double v0,double v1) {
                    v0=clamp(v0,0.,double(dynamics.rows));
                    v1=clamp(v1,0.,double(dynamics.rows));
                    if(v1-v0<5 || w<5)return;
                    if(cx-w*.5<=0. || cx+w*.5>=640.){
                        frame.clipped=true;
                        if(cx+w*.5>=4 && cx-w*.5<=636){
                            const int sign=cx<320?1:-1;
                            if(frame.hint&&frame.hint!=sign)frame.conflict=true;
                            frame.hint=frame.conflict?0:sign;
                        }
                        return;
                    }
                    const double theta=atan((320.-cx)/fx);
                    frame.points.push_back({fx*.067/(w*cos(theta)),theta});
                    frame.raw.emplace_back(cx,w);
                    frame.bounds.push_back({cx,w,v0,v1});
                };
                for(int k=0;k<(int)input.size();k++){
                    auto z=input[k];
                    double x=z[0]+channel.dx+round(channel.jitter*noise.z(variant,4*k));
                    double w=z[1]*(1.+channel.scale)+round(channel.jitter*noise.z(variant,4*k+1));
                    double t=z[2]+round(channel.jitter*noise.z(variant,4*k+2));
                    double b=z[3]+round(channel.jitter*noise.z(variant,4*k+3));
                    const double dh=.5*(b-t)*channel.height_bias;
                    t+=channel.dy-dh; b+=channel.dy+dh;
                    emit(x,w,t,b);
                    // Median normalised offset and height of the ten paired
                    // boxes in the stationary log. This is a sensitivity test.
                    if(channel.pair>0. && noise.uniform(variant,520+k)<channel.pair){
                        double h=b-t;
                        double y=(t+b)*.5+1.0833333333333333*h;
                        emit(x,w,y-.4857142857142857*h,y+.4857142857142857*h);
                    }
                }
            }
