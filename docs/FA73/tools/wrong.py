for k,o,a,b in [('fault',1798110232532066000,198.39,199.5),('l7',1791984957733924379,952.627,971.804)]:
 intervals=[tuple(map(int,x.split())) for x in open(k+'.txt')]
 intervals=[(i,j) for i,j in intervals if j!=o+round(a*1e9)]
 if k=='fault':a=193.68
 intervals.append((o+round(a*1e9),o+round(b*1e9)))
 with open(k+'_wrong.txt','w') as f:
  for x in sorted(intervals):print(*x,file=f)
