#pragma once
#include <bits/stdc++.h>
using namespace std;

// ── ThreadPool ────────────────────────────────────────────────────────────────
class ThreadPool {
private:
    vector<thread> workers;
    queue<function<void()>> tasks;
    mutable mutex queue_mutex;
    condition_variable condition;
    atomic<bool> stop_flag;
public:
    explicit ThreadPool(size_t threads=1): stop_flag(false) {
        for (size_t i=0;i<threads;++i)
            workers.emplace_back([this]{
                while(true){
                    function<void()> task;
                    { unique_lock<mutex> lk(queue_mutex);
                      condition.wait(lk,[this]{return stop_flag||!tasks.empty();});
                      if(stop_flag&&tasks.empty()) return;
                      task=move(tasks.front()); tasks.pop(); }
                    task();
                }
            });
    }
    template<class F,class...Args>
    auto enqueue(F&&f,Args&&...args)->future<typename invoke_result<F,Args...>::type>{
        using R=typename invoke_result<F,Args...>::type;
        auto task=make_shared<packaged_task<R()>>(bind(forward<F>(f),forward<Args>(args)...));
        future<R> res=task->get_future();
        { unique_lock<mutex> lk(queue_mutex);
          if(stop_flag) throw runtime_error("stopped");
          tasks.emplace([task](){(*task)();}); }
        condition.notify_one(); return res;
    }
    ~ThreadPool(){
        {unique_lock<mutex> lk(queue_mutex); stop_flag=true;}
        condition.notify_all();
        for(auto&w:workers) w.join();
    }
};

// ── Constants ─────────────────────────────────────────────────────────────────
static const int MAX_W = 64;
static const int MAX_H = 40;
static const int GRID  = MAX_W * MAX_H;
static const int INF   = 1e9;
static const int TL_MS = 35;

static const int DX[4] = {0,0,-1,1};
static const int DY[4] = {-1,1,0,0};
static const char* DNAME[4] = {"UP","DOWN","LEFT","RIGHT"};

enum Role { COLLECTOR=0, BLOCKER=1 };

inline void   bsSet(bitset<2560>&bs,int p){ if(p>=0&&p<2560) bs.set(p); }
inline int    enc(int x,int y){ return y*MAX_W+x; }
inline int    ex(int e)       { return e%MAX_W; }
inline int    ey(int e)       { return e/MAX_W; }

// W and H are per-bot-instance — passed via BotState
struct BotState; // forward

// ── Snake ─────────────────────────────────────────────────────────────────────
struct Snake {
    int id=-1;
    vector<int> body;
    bool alive=true;
    Role role=COLLECTOR;

    int  head()    const { return body[0]; }
    int  length()  const { return (int)body.size(); }
    bool isShort() const { return length()<=4; }
};

// ── BotState — all per-instance state ────────────────────────────────────────
// (replaces global W, H, g_platforms, g_myIds, g_oppIds, g_timeout)
struct BotState {
    int W=0, H=0;
    bitset<2560> platforms;
    vector<int>  myIds, oppIds;
    atomic<bool> timeout{false};
    unordered_map<int,deque<int>> headHist;
    ThreadPool pool{1};

    bool inBounds(int x,int y) const { return x>=0&&x<W&&y>=0&&y<H; }
};

// ── Core algorithms (take BotState& instead of globals) ──────────────────────

bitset<2560> buildObstacles(const Snake& snake,
                             const unordered_map<int,Snake>& all,
                             const BotState& bs) {
    bitset<2560> obs = bs.platforms;
    for (int i=1;i<(int)snake.body.size()-1;i++) bsSet(obs,snake.body[i]);
    for (int oid:bs.oppIds) if(all.count(oid)) for(int c:all.at(oid).body) bsSet(obs,c);
    for (int aid:bs.myIds) {
        if(aid==snake.id||!all.count(aid)) continue;
        const auto& ally=all.at(aid);
        for(int i=0;i<(int)ally.body.size()-1;i++) bsSet(obs,ally.body[i]);
    }
    return obs;
}

bitset<2560> allOtherBodies(const Snake& snake,
                              const unordered_map<int,Snake>& all) {
    bitset<2560> b;
    for(auto&[id,s]:all) if(id!=snake.id) for(int c:s.body) bsSet(b,c);
    return b;
}

int floodFill(int start, const bitset<2560>& obs, const BotState& bs, int limit=50) {
    if(obs[start]) return 0;
    queue<int> q; bitset<2560> vis;
    q.push(start); vis.set(start);
    int cnt=0;
    while(!q.empty()&&cnt<limit){
        int c=q.front();q.pop(); cnt++;
        int x=ex(c),y=ey(c);
        for(int d=0;d<4;d++){
            int nx=x+DX[d],ny=y+DY[d];
            if(!bs.inBounds(nx,ny)) continue;
            int nc=enc(nx,ny);
            if(obs[nc]||vis[nc]) continue;
            vis.set(nc); q.push(nc);
        }
    }
    return cnt;
}

bool isSafe(int pos, const Snake& snake, const bitset<2560>& obs,
            const bitset<2560>& others, const BotState& bs, bool isEnergyTarget=false) {
    if(snake.isShort()&&others[pos]) return false;
    if(isEnergyTarget) return true;
    if(floodFill(pos,obs,bs,20)<5) return false;
    return true;
}

int bfsToTargets(const Snake& snake, const bitset<2560>& targets,
                 const bitset<2560>& obs, const bitset<2560>& others,
                 const BotState& bs, int* outTarget=nullptr) {
    if(targets.none()) return -1;
    int start=snake.head();
    queue<pair<int,int>> q;
    bitset<2560> vis; vector<int> fd(2560,-1);
    vis.set(start);
    int x0=ex(start),y0=ey(start);
    for(int d=0;d<4;d++){
        int nx=x0+DX[d],ny=y0+DY[d];
        if(!bs.inBounds(nx,ny)) continue;
        int nc=enc(nx,ny);
        if(obs[nc]||vis[nc]) continue;
        if(!isSafe(nc,snake,obs,others,bs)) continue;
        vis.set(nc); fd[nc]=d; q.push({nc,d});
    }
    while(!q.empty()){
        auto[c,f]=q.front();q.pop();
        if(targets[c]){if(outTarget)*outTarget=c; return f;}
        int x=ex(c),y=ey(c);
        for(int d=0;d<4;d++){
            int nx=x+DX[d],ny=y+DY[d];
            if(!bs.inBounds(nx,ny)) continue;
            int nc=enc(nx,ny);
            if(obs[nc]||vis[nc]) continue;
            vis.set(nc); fd[nc]=f; q.push({nc,f});
        }
    }
    return -1;
}

int bestOpen(const Snake& snake, const bitset<2560>& obs,
             const bitset<2560>& others, const BotState& bs, bool ignoreSafety=false) {
    int bDir=-1,bScore=-1;
    int x0=ex(snake.head()),y0=ey(snake.head());
    for(int d=0;d<4;d++){
        int nx=x0+DX[d],ny=y0+DY[d];
        if(!bs.inBounds(nx,ny)) continue;
        int nc=enc(nx,ny);
        if(obs[nc]) continue;
        int score=floodFill(nc,obs,bs,20);
        if(!ignoreSafety&&!isSafe(nc,snake,obs,others,bs)) score/=4;
        if(score>bScore){bScore=score;bDir=d;}
    }
    return bDir;
}

pair<int,int> voronoi(const vector<int>& myH, const vector<int>& oppH,
                       const bitset<2560>& obs, const BotState& bs) {
    vector<uint8_t> owner(2560,255);
    vector<int> dist(2560,-1);
    queue<tuple<int,int,int>> q;
    for(int h:myH) if(!obs[h]&&owner[h]==255){owner[h]=0;dist[h]=0;q.push({h,0,0});}
    for(int h:oppH) if(!obs[h]){
        if(owner[h]==0) owner[h]=2;
        else if(owner[h]==255){owner[h]=1;dist[h]=0;q.push({h,0,1});}
    }
    while(!q.empty()){
        auto[c,d,o]=q.front();q.pop();
        if(dist[c]>=0&&dist[c]<d) continue;
        int x=ex(c),y=ey(c);
        for(int dir=0;dir<4;dir++){
            int nx=x+DX[dir],ny=y+DY[dir];
            if(!bs.inBounds(nx,ny)) continue;
            int nc=enc(nx,ny);
            if(obs[nc]) continue;
            if(owner[nc]==255){owner[nc]=o;dist[nc]=d+1;q.push({nc,d+1,o});}
            else if(dist[nc]==d+1&&owner[nc]!=o&&owner[nc]!=2) owner[nc]=2;
        }
    }
    int m=0,op=0;
    for(int i=0;i<2560;i++){if(owner[i]==0)m++;else if(owner[i]==1)op++;}
    return{m,op};
}

vector<int> bfsFromHead(int start, const bitset<2560>& obs, const BotState& bs, int limit) {
    vector<int> dist(2560,-1);
    queue<pair<int,int>> q;
    dist[start]=0; q.push({start,0});
    while(!q.empty()){
        auto[c,d]=q.front();q.pop();
        if(d>=limit) continue;
        int x=ex(c),y=ey(c);
        for(int di=0;di<4;di++){
            int nx=x+DX[di],ny=y+DY[di];
            if(!bs.inBounds(nx,ny)) continue;
            int nc=enc(nx,ny);
            if(obs[nc]||dist[nc]>=0) continue;
            dist[nc]=d+1; q.push({nc,d+1});
        }
    }
    return dist;
}

int evaluate(const vector<Snake>& myS, const vector<Snake>& oppS,
             const bitset<2560>& energy, const BotState& bs) {
    vector<const Snake*> am,ao;
    for(auto&s:myS) if(s.alive) am.push_back(&s);
    for(auto&s:oppS) if(s.alive) ao.push_back(&s);
    if(am.empty()) return -INF;
    if(ao.empty()) return  INF;

    bitset<2560> obs=bs.platforms;
    for(auto s:am) for(int c:s->body) bsSet(obs,c);
    for(auto s:ao) for(int c:s->body) bsSet(obs,c);

    vector<int> mh,oh;
    for(auto s:am) mh.push_back(s->head());
    for(auto s:ao) oh.push_back(s->head());
    auto[mc,oc]=voronoi(mh,oh,obs,bs);

    int ml=0,ol=0;
    for(auto s:am) ml+=s->length();
    for(auto s:ao) ol+=s->length();

    const int REACH=8;
    vector<vector<int>> myD,oppD;
    for(auto s:am)  myD.push_back(bfsFromHead(s->head(),obs,bs,REACH));
    for(auto o:ao)  oppD.push_back(bfsFromHead(o->head(),obs,bs,REACH));

    int eb=0,oppEb=0;
    for(int e=0;e<2560;e++){
        if(!energy[e]) continue;
        int myB=INT_MAX; for(auto&dm:myD)  if(dm[e]>=0&&dm[e]<myB) myB=dm[e];
        int opB=INT_MAX; for(auto&dm:oppD) if(dm[e]>=0&&dm[e]<opB) opB=dm[e];
        if(myB<INT_MAX){
            if(myB<opB) eb+=(REACH+1-myB)*2;
            else if(myB==opB) eb+=(REACH+1-myB);
        }
        if(opB<INT_MAX&&opB<myB) oppEb+=(REACH+1-opB);
    }

    int mob=0;
    for(auto s:am){
        int sp=floodFill(s->head(),obs,bs,20);
        if(sp<5) mob-=15; else if(sp<10) mob-=5;
    }
    int hd=0;
    for(auto s:am) for(auto o:ao){
        int d=abs(ex(s->head())-ex(o->head()))+abs(ey(s->head())-ey(o->head()));
        if(d<=2) hd-=(o->length()>=s->length())?30:10;
    }
    return (mc-oc)*3+(ml-ol)*10+eb-oppEb+mob+hd;
}

void applyGravity(Snake& s, const bitset<2560>& obs,
                  const bitset<2560>& energy, const BotState& bs) {
    if(!s.alive) return;
    while(true){
        bool sup=false;
        for(int c:s.body){
            int bx=ex(c),by=ey(c)+1;
            if(!bs.inBounds(bx,by)){sup=true;break;}
            int bc=enc(bx,by);
            if(obs[bc]||energy[bc]){sup=true;break;}
        }
        if(sup) break;
        vector<int> nb; bool fo=false;
        for(int c:s.body){
            int nx=ex(c),ny=ey(c)+1;
            if(!bs.inBounds(nx,ny)){fo=true;break;}
            nb.push_back(enc(nx,ny));
        }
        if(fo){s.alive=false;return;}
        s.body=nb;
    }
}

void simMove(Snake& s, int d, bitset<2560>& energy,
             const bitset<2560>& obs, const BotState& bs) {
    int nx=ex(s.head())+DX[d], ny=ey(s.head())+DY[d];
    if(!bs.inBounds(nx,ny)){
        if(s.length()<=3) s.alive=false;
        else s.body.erase(s.body.begin());
        return;
    }
    int nc=enc(nx,ny);
    if(obs[nc]){
        if(s.length()<=3) s.alive=false;
        else s.body.erase(s.body.begin());
    } else if(energy[nc]){
        s.body.insert(s.body.begin(),nc);
        energy.reset(nc);
    } else {
        s.body.insert(s.body.begin(),nc);
        s.body.pop_back();
    }
    if(s.alive) applyGravity(s,obs,energy,bs);
}

vector<int> orderMoves(const Snake& snake, const bitset<2560>& obs,
                        const bitset<2560>& energy, const BotState& bs) {
    vector<pair<int,int>> scored;
    int x0=ex(snake.head()),y0=ey(snake.head());
    for(int d=0;d<4;d++){
        int nx=x0+DX[d],ny=y0+DY[d];
        if(!bs.inBounds(nx,ny)) continue;
        int nc=enc(nx,ny);
        if(obs[nc]) continue;
        int score=floodFill(nc,obs,bs,30);
        for(int e=0;e<2560;e++){
            if(!energy[e]) continue;
            int dist=abs(ex(nc)-ex(e))+abs(ey(nc)-ey(e));
            if(dist<=3) score+=max(0,4-dist)*5;
        }
        scored.emplace_back(score,d);
    }
    sort(scored.begin(),scored.end(),[](auto&a,auto&b){return a.first>b.first;});
    vector<int> dirs;
    for(auto&[s,d]:scored) dirs.push_back(d);
    return dirs;
}

struct MMR { int score; vector<int> dirs; };

MMR minimax(vector<Snake> myS, vector<Snake> oppS, bitset<2560> energy,
            int depth, int alpha, int beta, bool isMax,
            const BotState& bs) {
    if(bs.timeout||depth==0) return{evaluate(myS,oppS,energy,bs),{}};

    vector<int> ami,aoi;
    for(int i=0;i<(int)myS.size();i++) if(myS[i].alive) ami.push_back(i);
    for(int i=0;i<(int)oppS.size();i++) if(oppS[i].alive) aoi.push_back(i);
    if(ami.empty()) return{-INF,{}};
    if(aoi.empty()) return{ INF,{}};

    bitset<2560> obs=bs.platforms;
    for(int i:ami) for(int j=1;j<(int)myS[i].body.size()-1;j++) bsSet(obs,myS[i].body[j]);
    for(int i:aoi) for(int c:oppS[i].body) bsSet(obs,c);

    if(isMax){
        MMR best{-INF,vector<int>(ami.size(),0)};
        for(int si=0;si<(int)ami.size();si++){
            int bi=ami[si],bDir=0,bScore=-INF;
            auto od=orderMoves(myS[bi],obs,energy,bs);
            for(int d:od){
                if(bs.timeout) break;
                vector<Snake> nm=myS; bitset<2560> ne=energy;
                simMove(nm[bi],d,ne,obs,bs);
                auto r=minimax(nm,oppS,ne,depth-1,alpha,beta,false,bs);
                if(r.score>bScore){bScore=r.score;bDir=d;}
                alpha=max(alpha,r.score);
                if(beta<=alpha) break;
            }
            best.dirs[si]=bDir;
            best.score=max(best.score,bScore);
        }
        return best;
    } else {
        MMR best{INF,{}};
        for(int si:aoi){
            auto od=orderMoves(oppS[si],obs,energy,bs);
            for(int d:od){
                if(bs.timeout) break;
                vector<Snake> no=oppS; bitset<2560> ne=energy;
                simMove(no[si],d,ne,obs,bs);
                auto r=minimax(myS,no,ne,depth-1,alpha,beta,true,bs);
                best.score=min(best.score,r.score);
                beta=min(beta,r.score);
                if(beta<=alpha) break;
            }
        }
        return best;
    }
}

void assignRoles(vector<Snake>& mySnakes, const unordered_map<int,Snake>& all,
                 const BotState& bs) {
    for(auto&s:mySnakes) s.role=COLLECTOR;
    int blockerIdx=-1, bestDist=4;
    for(int si=0;si<(int)mySnakes.size();si++){
        auto& snake=mySnakes[si];
        for(int oid:bs.oppIds){
            if(!all.count(oid)) continue;
            const auto& opp=all.at(oid);
            if(snake.length()<=opp.length()+1) continue;
            int d=abs(ex(snake.head())-ex(opp.head()))
                 +abs(ey(snake.head())-ey(opp.head()));
            if(d<bestDist){bestDist=d;blockerIdx=si;}
        }
    }
    if(blockerIdx>=0) mySnakes[blockerIdx].role=BLOCKER;
}

bitset<2560> preReserveEnergy(const vector<Snake>& mySnakes,
                               const bitset<2560>& energy) {
    bitset<2560> reserved;
    for(auto& snake:mySnakes){
        if(snake.role!=COLLECTOR) continue;
        int bD=INT_MAX,target=-1;
        int x0=ex(snake.head()),y0=ey(snake.head());
        for(int e=0;e<2560;e++){
            if(!energy[e]||reserved[e]) continue;
            int d=abs(ex(e)-x0)+abs(ey(e)-y0);
            if(d<bD){bD=d;target=e;}
        }
        if(target>=0) reserved.set(target);
    }
    return reserved;
}

// ── decideTurn: the per-snake decision logic, returns map<id,dir> ─────────────
unordered_map<int,int> decideTurn(
        const unordered_map<int,Snake>& all,
        const bitset<2560>& energy,
        BotState& bs,
        bool silent=true) {

    vector<int> aliveM, aliveO;
    for(int id:bs.myIds)  if(all.count(id)) aliveM.push_back(id);
    for(int id:bs.oppIds) if(all.count(id)) aliveO.push_back(id);
    sort(aliveM.begin(),aliveM.end(),[&](int a,int b){
        return all.at(a).length()>all.at(b).length();
    });

    vector<Snake> mySnakes, oppSnakes;
    for(int id:aliveM)  mySnakes.push_back(all.at(id));
    for(int id:aliveO)  oppSnakes.push_back(all.at(id));

    assignRoles(mySnakes,all,bs);
    bitset<2560> reserved=preReserveEnergy(mySnakes,energy);
    for(auto&s:mySnakes){
        // write role back — cast away const for local copy
        const_cast<Snake&>(all.at(s.id)).role=s.role;
    }

    int totalAlive=(int)(aliveM.size()+aliveO.size());
    int maxDepth;
    if(totalAlive<=2) maxDepth=5;
    else if(totalAlive<=4) maxDepth=4;
    else if(totalAlive<=6) maxDepth=3;
    else maxDepth=2;

    bs.timeout=false;
    auto future=bs.pool.enqueue([mySnakes,oppSnakes,energy,maxDepth,&bs]()->MMR{
        MMR best; best.score=-INF;
        for(int depth=2;depth<=maxDepth&&!bs.timeout;depth++){
            auto res=minimax(mySnakes,oppSnakes,energy,depth,-INF,INF,true,bs);
            if(!res.dirs.empty()) best=res;
        }
        return best;
    });

    MMR mmResult;
    if(future.wait_for(chrono::milliseconds(TL_MS))!=future_status::ready){
        bs.timeout=true;
        if(future.wait_for(chrono::milliseconds(10))==future_status::ready)
            mmResult=future.get();
    } else {
        mmResult=future.get();
    }
    vector<int> mmDirs=mmResult.dirs;

    unordered_map<int,int> result;

    for(int si=0;si<(int)aliveM.size();si++){
        int sid=aliveM[si];
        const Snake& snake=all.at(sid);

        bs.headHist[sid].push_back(snake.head());
        if((int)bs.headHist[sid].size()>4) bs.headHist[sid].pop_front();

        bool stuck=false;
        {
            auto& h=bs.headHist[sid];
            int n=(int)h.size();
            if(n>=3){
                if(h[0]==h[1]&&h[1]==h[2]) stuck=true;
                if(h[0]==h[2]&&h[0]!=h[1]) stuck=true;
            }
            if(n>=4&&h[0]==h[2]&&h[1]==h[3]&&h[0]!=h[1]) stuck=true;
        }

        // Need mutable snake for obs building — all is const here, cast ok (no body mutation)
        auto obs=buildObstacles(snake,all,bs);
        auto others=allOtherBodies(snake,all);
        int dir=-1;

        if(stuck){
            for(int d:{2,3,0,1}){
                int nx=ex(snake.head())+DX[d],ny=ey(snake.head())+DY[d];
                if(!bs.inBounds(nx,ny)) continue;
                if(obs[enc(nx,ny)]) continue;
                dir=d; break;
            }
            if(dir<0) dir=bestOpen(snake,obs,others,bs,false);
            if(dir<0){
                auto obsNT=obs;
                if(!snake.body.empty()) obsNT.reset(snake.body.back());
                for(int d:{2,3,0,1}){
                    int nx=ex(snake.head())+DX[d],ny=ey(snake.head())+DY[d];
                    if(!bs.inBounds(nx,ny)) continue;
                    if(obsNT[enc(nx,ny)]) continue;
                    dir=d; break;
                }
            }
            bs.headHist[sid].clear();
        } else {
            if(si<(int)mmDirs.size()){
                int md=mmDirs[si];
                int nx=ex(snake.head())+DX[md],ny=ey(snake.head())+DY[md];
                if(bs.inBounds(nx,ny)&&!obs[enc(nx,ny)]) dir=md;
            }
            if(dir<0){
                Role role=mySnakes[si].role;
                if(role==BLOCKER){
                    bitset<2560> oppHeads;
                    for(int oid:bs.oppIds){
                        if(!all.count(oid)) continue;
                        const auto& opp=all.at(oid);
                        if(snake.length()>opp.length()+1) oppHeads.set(opp.head());
                    }
                    if(oppHeads.any()) dir=bfsToTargets(snake,oppHeads,obs,others,bs);
                    if(dir<0) role=COLLECTOR;
                }
                if(role==COLLECTOR){
                    bitset<2560> myRes;
                    int bD=INT_MAX,myTarget=-1;
                    int x0=ex(snake.head()),y0=ey(snake.head());
                    for(int e=0;e<2560;e++){
                        if(!reserved[e]) continue;
                        int d=abs(ex(e)-x0)+abs(ey(e)-y0);
                        if(d<bD){bD=d;myTarget=e;}
                    }
                    if(myTarget>=0) myRes.set(myTarget);
                    int t=-1;
                    dir=bfsToTargets(snake,myRes,obs,others,bs,&t);
                    if(dir<0){
                        bitset<2560> fr=energy&~reserved;
                        dir=bfsToTargets(snake,fr,obs,others,bs,&t);
                        if(dir>=0&&t>=0) reserved.set(t);
                    }
                }
            }
            if(dir<0) dir=bfsToTargets(snake,energy,obs,others,bs);
            if(dir<0) dir=bestOpen(snake,obs,others,bs);
        }
        if(dir<0) dir=0;
        result[sid]=dir;
    }
    return result;
}
