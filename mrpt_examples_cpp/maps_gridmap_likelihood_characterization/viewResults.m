figure;

bmp = imread('test_gridmap2.png');

subplot(221);
imagesc(bmp);
title('The map');

subplot(222);
l=load('out_lik.txt');
imagesc(l), colormap(gray);
title('Likelihood field, in 2D');


subplot(2,2,3);
h=surf((l./max(l(:)))*50);
set(h,'LineStyle','none');
title('Likelihood field, in 3D');
axis equal;

subplot(224);
plot(l(100,:))
title('Cross section:');
